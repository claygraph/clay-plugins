#include "MeshToSDF.h"
#include "Parallel.h"
#include "InteriorFloodFill.h"
#include "../VolumeBooleanProfileScopes.h"
#include <cmath>
#include <algorithm>
#include <vector>

namespace clay::Geometry {

SDFGrid MakeSharedGrid(const AABB& combinedBounds,
                       float voxelSize,
                       float bandwidth)
{
    const float pad = bandwidth * voxelSize;
    const float jitter = voxelSize * (3.f / 8.f);

    const Vec3f origin = {
        combinedBounds.mn.x - pad + jitter,
        combinedBounds.mn.y - pad + jitter,
        combinedBounds.mn.z - pad + jitter
    };

    const float ext_x = (combinedBounds.mx.x - combinedBounds.mn.x) + 2.f * pad;
    const float ext_y = (combinedBounds.mx.y - combinedBounds.mn.y) + 2.f * pad;
    const float ext_z = (combinedBounds.mx.z - combinedBounds.mn.z) + 2.f * pad;

    const int nx = std::max(2, static_cast<int>(std::ceil(ext_x / voxelSize)) + 1);
    const int ny = std::max(2, static_cast<int>(std::ceil(ext_y / voxelSize)) + 1);
    const int nz = std::max(2, static_cast<int>(std::ceil(ext_z / voxelSize)) + 1);

    return SDFGrid(nx, ny, nz, origin, voxelSize, /*initVal=*/ pad);
}

void MeshToSDF(SDFGrid& grid,
               const float* verts, int vertCount,
               const int*   tris,  int triCount,
               float        bandwidth)
{
    if (triCount == 0 || vertCount == 0) return;

    TriangleBVH bvh;
    {
        ProfilerScope scope(VolumeBooleanProfileScopes::BVH);
        bvh.Build(verts, tris, triCount);
    }

    const float maxDist   = bandwidth * grid.VoxelSize();
    const float maxDistSq = maxDist * maxDist;

    const int nx = grid.Nx();
    const int ny = grid.Ny();
    const int nz = grid.Nz();

    {
        ProfilerScope scope(VolumeBooleanProfileScopes::Sampling);
        parallel_for(0, nx, [&](int ix) {
            for (int iy = 0; iy < ny; ++iy) {
                for (int iz = 0; iz < nz; ++iz) {
                    const Vec3f q = grid.PointPos(ix, iy, iz);

                    const auto r = bvh.ClosestPoint(q, maxDistSq);
                    if (r.triIndex < 0) continue;

                    const float w = bvh.WindingNumber(q);
                    const float sign = (w >= 0.5f) ? -1.f : 1.f;
                    const float sd = sign * std::sqrt(r.distSq);

                    float& cell = grid.At(ix, iy, iz);
                    if (std::abs(sd) < std::abs(cell)) {
                        cell = sd;
                    }
                }
            }
        }, /*chunkSize=*/ 1);
    }

    {
        ProfilerScope scope(VolumeBooleanProfileScopes::FloodFill);
        FillSdfInterior(grid.Data(), nx, ny, nz, -maxDist);
    }
}

} // namespace clay::Geometry
