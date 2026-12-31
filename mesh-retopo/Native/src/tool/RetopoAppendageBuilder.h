#pragma once

#include "RetopoHostContext.h"
#include "meshing/RetopoMeshing.h"
#include "tool/RetopoTypes.h"

#include <span>
#include <string>
#include <vector>

namespace clay::retopo {

struct RetopoAppendageRing {
    std::vector<SurfacePoint> points;
    Vec3                      centroid        = {0.0f, 0.0f, 0.0f};
    Vec3                      planeNormal     = {0.0f, 1.0f, 0.0f};
    float                     perimeter       = 0.0f;
    float                     effectiveRadius = 0.0f;
    float                     spineT          = 0.0f;
    bool                      autoCap         = false;
};

struct RetopoAppendageOptions {
    RetopoMeshSettings meshSettings;
    int                maxRings         = 14;
    float              bifurcationRatio = 1.65f;
    std::string        excludedObjectId;
};

struct RetopoAppendageResult {
    std::vector<Vec3>                centerline;
    std::vector<RetopoAppendageRing> rings;
    bool                             truncatedAtStart = false;
    bool                             truncatedAtEnd   = false;
    std::string                      status;

    bool Valid() const { return !rings.empty(); }
};

// Given a surface-projected spine stroke drawn along a finger, limb, horn, or
// other tubular appendage, walks manifold-local cross-section rings around the
// appendage, straightens them perpendicular to the smooth medial centerline,
// detects webbing/palm bifurcations and fingertip caps, and selects curvature-
// adaptive structural rings.
RetopoAppendageResult BuildRetopoAppendageRings(std::span<const SurfacePoint> spineStroke,
                                                const RetopoAppendageOptions& options,
                                                ClayCommandContext*           cmdCtx = nullptr);

} // namespace clay::retopo
