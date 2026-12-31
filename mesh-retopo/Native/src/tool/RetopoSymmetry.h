#pragma once

#include "meshing/RetopoMeshing.h"
#include "tool/RetopoTypes.h"

#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::retopo {

enum class RetopoSymmetryAxis {
    X,
    Y,
    Z,
};

enum class RetopoSymmetryDirection {
    PositiveToNegative,
    NegativeToPositive,
};

struct RetopoSymmetrySettings {
    bool enabled = false;
    RetopoSymmetryAxis axis = RetopoSymmetryAxis::X;
    RetopoSymmetryDirection direction =
        RetopoSymmetryDirection::PositiveToNegative;
    // Derived from the bound reference mesh; never authored in a definition.
    Mat4 localToWorld = Mat4::Identity();
    Mat4 worldToLocal = Mat4::Identity();
};

std::vector<std::string> RetopoSymmetryAxisOptions();
std::vector<std::string> RetopoSymmetryDirectionOptions();
RetopoSymmetryAxis RetopoSymmetryAxisFromToken(std::string_view token);
RetopoSymmetryDirection RetopoSymmetryDirectionFromToken(
    std::string_view token);
const char* RetopoSymmetryAxisToken(RetopoSymmetryAxis axis);
const char* RetopoSymmetryDirectionToken(RetopoSymmetryDirection direction);

int RetopoSymmetryAxisIndex(RetopoSymmetryAxis axis);
Vec3 RetopoSymmetryPlaneNormal(RetopoSymmetryAxis axis);
Vec3 RetopoSymmetryPlaneNormal(const RetopoSymmetrySettings& settings);
Vec3 ProjectToRetopoSymmetryPlane(const RetopoSymmetrySettings& settings, Vec3 world);
float RetopoSymmetrySignedCoordinate(const RetopoSymmetrySettings& settings,
                                     Vec3 world);
bool RetopoSymmetryPointAllowed(const RetopoSymmetrySettings& settings,
                                Vec3 world,
                                float tolerance = 0.0f);
float RetopoSymmetryWorldSnapTolerance(const CameraState& camera,
                                       Vec3 world,
                                       int viewportHeight,
                                       float snapPixels,
                                       float fallbackWorldSpacing);

bool ConstrainPointToRetopoSymmetry(const RetopoSymmetrySettings& settings,
                                    float snapTolerance,
                                    Vec3& world);
bool ConstrainSurfacePointToRetopoSymmetry(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    SurfacePoint& point);
bool ConstrainStrokeSampleToRetopoSymmetry(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    StrokeSample& sample);
bool ApplyRetopoSymmetryConstraintToSnapshot(
    const RetopoSymmetrySettings& settings,
    float snapTolerance,
    Snapshot& snapshot);
Snapshot BuildRetopoSymmetryMeshingSnapshot(
    const Snapshot& source,
    const RetopoSymmetrySettings& settings,
    float lineTolerance);
std::vector<StrokeSample> CollapseRetopoSymmetryLineRuns(
    std::span<const StrokeSample> samples,
    float minDistance);

std::vector<BoundaryConstraint> FilterRetopoBoundaryConstraintsForSymmetry(
    const std::vector<BoundaryConstraint>& constraints,
    const RetopoSymmetrySettings& settings,
    float tolerance);

bool BuildSymmetricRetopoMeshResult(const RetopoMeshBuildResult& source,
                                    const RetopoSymmetrySettings& settings,
                                    float mergeThreshold,
                                    RetopoMeshBuildResult& result,
                                    std::string* error = nullptr);

} // namespace clay::retopo
