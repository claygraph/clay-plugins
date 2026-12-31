#pragma once

#include "tool/RetopoTypes.h"
#include "meshing/RetopoPatchPattern.h"
#include "meshing/RetopoSurfaceChart.h"

#include <optional>
#include <string>
#include <vector>

namespace clay::retopo {
class RetopoMeshBuilder;

// Kept only for one meshing invocation, to constrain assembled fairing to
// each accepted patch's own reference disk rather than a spatial reprojection.
struct RetopoFittingDomain {
    RetopoSurfaceChart              chart;
    std::vector<int>                vertices;
    std::vector<RetopoUV>           uv;
    std::vector<std::array<int, 4>> quads;
    int                             pinnedPoleLocal = -1;
    RetopoUV                        poleTargetUV    = {0.0, 0.0};
    bool                            hasPoleTarget   = false;
};
void FairRetopoMeshGeometry(RetopoMeshBuilder& builder, const std::vector<std::vector<int>>& faces,
                            std::vector<RetopoFittingDomain>& domains, int iterations, float strength);

// Fit in a validated surface chart, improve physical cell quality there, and
// lift by source-triangle barycentrics. Shared guide samples never move.
bool FitRetopoPatchGeometry(const RetopoPatchPattern& pattern, const std::vector<std::vector<int>>& boundary,
                            RetopoMeshBuilder& builder, const RetopoSurfaceChart& chart,
                            std::vector<std::vector<int>>& faces, std::string& error, size_t& remainingTrialMoves,
                            int qualityIterations, float qualityStrength, RetopoFittingDomain* domain = nullptr,
                            std::span<const RetopoUV> boundaryUVs    = {},
                            std::optional<Vec3>       softPoleTarget = std::nullopt);

bool RetopoFacesHaveValidGeometry(const RetopoMeshBuilder& builder, const std::vector<std::vector<int>>& faces);
} // namespace clay::retopo
