#pragma once

#include "tool/RetopoTypes.h"

#include <array>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace clay::retopo {

using RetopoUV = std::array<double, 2>;

// Invocation-owned, immutable after Parameterize(). Both source and proxy
// charts use the same checked triangular disk and inverse-map implementation.
// Source points belong to the cut reference, never to a ray-picked surface.
class RetopoSurfaceChart {
public:
    struct Sample {
        SurfacePoint point;
        Vec3         du, dv;
    };
    std::vector<SurfacePoint>       points;
    std::vector<std::array<int, 3>> triangles;
    std::vector<FaceId>             triangleFaces;
    // Signed double source-cell areas relative to the reference winding.
    // Reorientation changes their sign, not their source-element identity.
    std::vector<double> referenceTriangleAreas;
    std::vector<int>    boundary;
    std::vector<int>    guideVertices;

    bool Parameterize(std::string& error);
    // Certify disk topology/direction without requiring a float inverse map.
    // Parameterize additionally rejects degenerate geometry.
    bool   OrientDiskTopology(std::string& error);
    double SurfaceOrientation() const;
    // +1/-1 only for consistent source winding; 0 means unbound/ambiguous.
    int                       SourceBoundaryOrientation() const;
    bool                      BuildProxy(std::span<const SurfacePoint> guides, std::string& error);
    std::optional<Sample>     Evaluate(RetopoUV uv) const;
    // Project a world-space point onto the closest source triangle in this
    // chart and return its interpolated UV inside the chart domain.
    std::optional<RetopoUV>   ProjectWorldToUV(Vec3 world) const;
    std::span<const RetopoUV> UVs() const { return uv_; }
    RetopoUV                  GuideUV(size_t i) const { return uv_[guideVertices[i]]; }

private:
    bool                          Prepare(std::string& error, bool parameterize);
    std::vector<RetopoUV>         uv_;
    int                           gridSize_ = 0;
    std::vector<std::vector<int>> grid_;
};
} // namespace clay::retopo
