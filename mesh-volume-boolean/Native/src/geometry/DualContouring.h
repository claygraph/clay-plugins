#pragma once

/**
 * Clay Graph Geometry Engine — DualContouring.h
 *
 * Extracts a polygonal mesh from a signed distance field using
 * Dual Contouring (Ju et al., "Dual Contouring of Hermite Data", 2002).
 */

#include "SDFGrid.h"
#include <vector>

namespace clay::Geometry {

struct DCMesh {
    std::vector<float>               verts;   // [x0,y0,z0, x1,y1,z1, ...]
    std::vector<std::vector<int>>    faces;   // each face = list of vertex indices
};

DCMesh ExtractSurface(const SDFGrid& grid,
                      float isovalue   = 0.f,
                      float adaptivity = 0.f);

void SmoothMesh(DCMesh& mesh, int iterations);

} // namespace clay::Geometry
