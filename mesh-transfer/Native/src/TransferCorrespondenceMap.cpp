#include "TransferCorrespondenceMap.h"
#include "TransferStaging.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace clay::transfer {
namespace {

std::vector<std::vector<int>> ExpandFaces(const FlatIndexLists& faces) {
    return faces.ToNested();
}

float BoundsDiagonal(std::span<const Vec3> positions) {
    if (positions.empty()) return 0.0f;
    Vec3 minimum = positions.front();
    Vec3 maximum = positions.front();
    for (Vec3 position : positions) {
        minimum = clay::ext::Min(minimum, position);
        maximum = clay::ext::Max(maximum, position);
    }
    return (maximum - minimum).Length();
}

} // namespace

std::shared_ptr<const TransferCorrespondenceMap>
TransferCorrespondenceMap::Build(
    TransferRevisionFingerprint fingerprint,
    TransferMeshSnapshot source,
    TransferMeshSnapshot target,
    std::vector<TransferLandmarkPair> landmarks,
    TransferSolverOptions options,
    EmbeddedDeformationGraph graph,
    std::vector<Vec3> solvedTargetPositions,
    TransferQualityDiagnostics diagnostics,
    std::vector<TransferDiagnosticPoint> diagnosticPoints,
    uint64_t solutionFingerprint,
    std::string* error,
    const TransferCancellation& isCancelled) {
    if (!fingerprint.IsValid() || !source.IsValid() || !target.IsValid()) {
        if (error) *error = "Transfer map inputs have an invalid revision fingerprint.";
        return nullptr;
    }
    if (solvedTargetPositions.size() != target.VertexCount()) {
        if (error) *error = "Solved target position count does not match the target mesh.";
        return nullptr;
    }

    auto map = std::shared_ptr<TransferCorrespondenceMap>(new TransferCorrespondenceMap());
    map->fingerprint_ = std::move(fingerprint);
    map->source_ = std::move(source);
    map->target_ = std::move(target);
    map->landmarks_ = std::move(landmarks);
    map->options_ = options;
    map->graph_ = std::move(graph);
    map->solvedTargetPositions_ = std::move(solvedTargetPositions);
    map->diagnostics_ = std::move(diagnostics);
    map->diagnosticPoints_ = std::move(diagnosticPoints);
    map->solutionFingerprint_ = solutionFingerprint;

    std::vector<float> sourceVertices;
    sourceVertices.reserve(map->source_.VertexCount() * 3u);
    map->sourcePositions_.reserve(map->source_.VertexCount());
    const Mat4 sourceToSolve = map->SourceLocalToSolve();
    for (size_t vertex = 0; vertex < map->source_.VertexCount(); ++vertex) {
        const size_t offset = vertex * 3u;
        const Vec3 position = sourceToSolve.TransformPoint({
            map->source_.mesh->vertices[offset],
            map->source_.mesh->vertices[offset + 1u],
            map->source_.mesh->vertices[offset + 2u]});
        map->sourcePositions_.push_back(position);
        sourceVertices.insert(sourceVertices.end(), {position.x, position.y, position.z});
    }
    if (!map->sourceSurface_.Build(sourceVertices, ExpandFaces(map->source_.mesh->faces))) {
        if (error) *error = "Fixed source surface acceleration could not be built.";
        return nullptr;
    }

    std::vector<float> targetVertices;
    targetVertices.reserve(map->solvedTargetPositions_.size() * 3u);
    for (Vec3 position : map->solvedTargetPositions_)
        targetVertices.insert(targetVertices.end(), {position.x, position.y, position.z});
    if (!map->solvedTargetSurface_.Build(targetVertices, ExpandFaces(map->target_.mesh->faces))) {
        if (error) *error = "Solved target surface acceleration could not be built.";
        return nullptr;
    }

    const float diagonal = BoundsDiagonal(map->sourcePositions_);
    map->maximumQueryDistance_ = std::max(
        1.0e-5f, diagonal * std::max(0.001f, options.maximumDistanceFraction));

    map->errorColors_ = BuildTransferErrorColors(*map, isCancelled);
    if (map->errorColors_.size() != map->target_.VertexCount() * 4u) {
        if (error) *error = "Transfer error preview preparation cancelled.";
        return nullptr;
    }
    return std::shared_ptr<const TransferCorrespondenceMap>(std::move(map));
}

std::optional<TransferSurfaceLocator>
TransferCorrespondenceMap::RaycastSolvedTarget(const Ray& worldRay) const {
    return RaycastSurface(solvedTargetSurface_, target_, worldRay);
}

std::optional<TransferSurfaceLocator>
TransferCorrespondenceMap::RaycastSource(const Ray& worldRay) const {
    return RaycastSurface(sourceSurface_, source_, worldRay);
}

std::optional<TransferSurfaceLocator>
TransferCorrespondenceMap::RaycastSurface(
    const TriangleSurfaceIndex& surface,
    const TransferMeshSnapshot& owner,
    const Ray& worldRay) const {
    const Mat4 worldToSolve = TargetSolveToWorld().Inverse();
    const Ray solveRay{worldToSolve.TransformPoint(worldRay.origin),
                       SafeNormalize(worldToSolve.TransformVector(worldRay.direction))};
    const auto hit = surface.Raycast(solveRay);
    if (!hit) return std::nullopt;
    const auto& triangle = hit->triangle;
    const int denseFace = hit->faceIndex;
    const Vec3 barycentric = hit->barycentric;

    const auto positionAt = [&](int vertex) {
        const size_t offset = static_cast<size_t>(vertex) * 3u;
        return Vec3{owner.mesh->vertices[offset],
                    owner.mesh->vertices[offset + 1u],
                    owner.mesh->vertices[offset + 2u]};
    };
    const Vec3 targetA = positionAt(triangle[0]);
    const Vec3 targetB = positionAt(triangle[1]);
    const Vec3 targetC = positionAt(triangle[2]);
    Vec3 targetNormal = (targetB - targetA).Cross(targetC - targetA);
    targetNormal = targetNormal.LengthSq() > 1.0e-12f
        ? SafeNormalize(targetNormal) : Vec3{0.0f, 1.0f, 0.0f};
    const FaceId faceId = denseFace >= 0 &&
            static_cast<size_t>(denseFace) < owner.mesh->denseFaceIds.size()
        ? owner.mesh->denseFaceIds[static_cast<size_t>(denseFace)]
        : FaceId{static_cast<uint32_t>(denseFace)};
    return TransferSurfaceLocator{
        owner.meshId,
        faceId,
        triangle,
        barycentric,
        targetA * barycentric.x + targetB * barycentric.y +
            targetC * barycentric.z,
        targetNormal,
        owner.topologyRevision,
        owner.positionRevision,
    };
}

TransferSurfaceSample TransferCorrespondenceMap::QueryTargetPoint(
    Vec3 targetPoint,
    std::optional<Vec3> targetNormal) const {
    TransferSurfaceSample sample;
    sample.sourceMeshId = source_.meshId;
    if (!sourceSurface_.IsBuilt()) {
        sample.rejection = TransferSampleRejection::EmptySource;
        return sample;
    }

    const auto closest = sourceSurface_.FindClosestPoint(targetPoint, maximumQueryDistance_);
    if (!closest) {
        sample.rejection = TransferSampleRejection::OutsideDistanceLimit;
        return sample;
    }

    const auto& triangle = closest->triangle;
    const Vec3 normal = closest->normal.LengthSq() > 1.0e-12f
        ? closest->normal : Vec3{0.0f, 1.0f, 0.0f};

    float normalAgreement = 1.0f;
    if (targetNormal && targetNormal->LengthSq() > 1.0e-12f) {
        normalAgreement = normal.Dot(SafeNormalize(*targetNormal));
        if (normalAgreement < options_.minimumNormalAgreement) {
            sample.distance = closest->distance;
            sample.normalAgreement = normalAgreement;
            sample.rejection = TransferSampleRejection::NormalMismatch;
            return sample;
        }
    }

    sample.accepted = true;
    sample.sourceDenseFace = closest->faceIndex;
    sample.sourceDenseTriangle = closest->triangleIndex;
    if (closest->faceIndex >= 0 &&
        static_cast<size_t>(closest->faceIndex) < source_.mesh->denseFaceIds.size()) {
        sample.sourceFaceId =
            source_.mesh->denseFaceIds[static_cast<size_t>(closest->faceIndex)];
    } else {
        sample.sourceFaceId = FaceId{static_cast<uint32_t>(closest->faceIndex)};
    }
    if (closest->faceIndex >= 0) {
        sample.sourceMaterialId =
            std::string(source_.FaceMaterial(static_cast<size_t>(closest->faceIndex)));
    }
    sample.sourceTriangleDenseVertices = triangle;
    sample.barycentric = closest->barycentric;
    sample.sourcePoint = closest->point;
    sample.sourceNormal = normal;
    sample.distance = closest->distance;
    sample.normalAgreement = normalAgreement;
    sample.confidence = std::clamp(
        1.0f - closest->distance / maximumQueryDistance_, 0.0f, 1.0f);
    sample.rejection = TransferSampleRejection::None;
    return sample;
}

std::vector<TransferSurfaceSample> TransferCorrespondenceMap::QueryTargetPoints(
    std::span<const Vec3> targetPoints,
    std::span<const Vec3> targetNormals,
    const TransferCancellation& isCancelled) const {
    std::vector<TransferSurfaceSample> samples;
    samples.reserve(targetPoints.size());
    const bool hasNormals = targetNormals.size() == targetPoints.size();
    for (size_t index = 0; index < targetPoints.size(); ++index) {
        if ((index & 63u) == 0u && isCancelled && isCancelled()) break;
        samples.push_back(QueryTargetPoint(
            targetPoints[index],
            hasNormals ? std::optional<Vec3>(targetNormals[index])
                       : std::nullopt));
    }
    return samples;
}

} // namespace clay::transfer
