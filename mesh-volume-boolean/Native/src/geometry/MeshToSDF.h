#pragma once

/**
 * Clay Graph Geometry Engine — MeshToSDF.h
 *
 * Converts a world-space triangle mesh into a signed distance field stored
 * in a pre-allocated SDFGrid.
 */

#include "SDFGrid.h"
#include "BVH.h"

namespace clay::Geometry {

SDFGrid MakeSharedGrid(const AABB& combinedBounds,
                       float voxelSize,
                       float bandwidth);

void MeshToSDF(SDFGrid& grid,
               const float* verts, int vertCount,
               const int*   tris,  int triCount,
               float        bandwidth);

} // namespace clay::Geometry
