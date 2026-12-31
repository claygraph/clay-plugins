#pragma once

#include "TransferSurfaceIndex.h"
#include "TransferTypes.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace clay::transfer {

class TransferCorrespondenceMap {
public:
    static std::shared_ptr<const TransferCorrespondenceMap> Build(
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
        std::string* error = nullptr,
        const TransferCancellation& isCancelled = {});

    const TransferRevisionFingerprint& Fingerprint() const noexcept { return fingerprint_; }
    const TransferMeshSnapshot& Source() const noexcept { return source_; }
    const TransferMeshSnapshot& Target() const noexcept { return target_; }
    std::span<const TransferLandmarkPair> Landmarks() const noexcept { return landmarks_; }
    const TransferSolverOptions& Options() const noexcept { return options_; }
    const EmbeddedDeformationGraph& Graph() const noexcept { return graph_; }
    std::span<const Vec3> SourcePositions() const noexcept { return sourcePositions_; }
    std::span<const Vec3> SolvedTargetPositions() const noexcept { return solvedTargetPositions_; }
    const TransferQualityDiagnostics& Diagnostics() const noexcept { return diagnostics_; }
    std::span<const TransferDiagnosticPoint> DiagnosticPoints() const noexcept { return diagnosticPoints_; }
    std::span<const float> ErrorColors() const noexcept { return errorColors_; }
    uint64_t SolutionFingerprint() const noexcept { return solutionFingerprint_; }
    const TriangleSurfaceIndex& SourceSurface() const noexcept { return sourceSurface_; }
    const TriangleSurfaceIndex& SolvedTargetSurface() const noexcept { return solvedTargetSurface_; }
    float MaximumQueryDistance() const noexcept { return maximumQueryDistance_; }

    Mat4 SourceLocalToSolve() const noexcept {
        return MeshLocalToSolve(source_, options_.solveSpace);
    }
    Mat4 TargetLocalToSolve() const noexcept {
        return MeshLocalToSolve(target_, options_.solveSpace);
    }
    Mat4 SolveToTargetLocal() const noexcept {
        return SolveToMeshLocal(target_, options_.solveSpace);
    }
    Mat4 TargetSolveToWorld() const noexcept {
        return clay::transfer::TargetSolveToWorld(target_, options_.solveSpace);
    }

    std::optional<TransferSurfaceLocator> RaycastSolvedTarget(const Ray& worldRay) const;
    std::optional<TransferSurfaceLocator> RaycastSource(const Ray& worldRay) const;

    TransferSurfaceSample QueryTargetPoint(
        Vec3 targetPoint,
        std::optional<Vec3> targetNormal = std::nullopt) const;

    std::vector<TransferSurfaceSample> QueryTargetPoints(
        std::span<const Vec3> targetPoints,
        std::span<const Vec3> targetNormals = {},
        const TransferCancellation& isCancelled = {}) const;

private:
    TransferCorrespondenceMap() = default;

    std::optional<TransferSurfaceLocator> RaycastSurface(
        const TriangleSurfaceIndex& surface,
        const TransferMeshSnapshot& owner,
        const Ray& worldRay) const;

    TransferRevisionFingerprint fingerprint_;
    TransferMeshSnapshot source_;
    TransferMeshSnapshot target_;
    std::vector<TransferLandmarkPair> landmarks_;
    TransferSolverOptions options_;
    EmbeddedDeformationGraph graph_;
    std::vector<Vec3> sourcePositions_;
    std::vector<Vec3> solvedTargetPositions_;
    TransferQualityDiagnostics diagnostics_;
    std::vector<TransferDiagnosticPoint> diagnosticPoints_;
    std::vector<float> errorColors_;
    TriangleSurfaceIndex sourceSurface_;
    TriangleSurfaceIndex solvedTargetSurface_;
    float maximumQueryDistance_ = 1.0f;
    uint64_t solutionFingerprint_ = 0u;
};

} // namespace clay::transfer
