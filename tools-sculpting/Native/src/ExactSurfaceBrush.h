#pragma once

#include "MeshSnapshot.h"

#include <vector>

namespace clay::sculpting {

// Computes continuous polyhedral geodesic distances on a local surface patch
// using geometry-central's exact MMP geodesic solver.
// Returns false when the exact solver cannot be constructed so callers can use
// their conservative edge-geodesic fallback.
bool FindVerticesInBrushExactGeodesic(
    const MeshSnapshot& snapshot,
    const Mat4& worldTransform,
    const Mat4& invWorldTransform,
    const Vec3& hitPointWorld,
    int hitFaceIndex,
    float worldRadius,
    float hardness,
    std::vector<VertexInBrush>& outVertices);

} // namespace clay::sculpting
