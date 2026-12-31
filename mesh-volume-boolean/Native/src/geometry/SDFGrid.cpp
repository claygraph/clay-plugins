#include "SDFGrid.h"
#include <cassert>

namespace clay::Geometry {

SDFGrid::SDFGrid(int nx, int ny, int nz,
                 Vec3f origin, float voxelSize, float initVal)
    : nx_(nx), ny_(ny), nz_(nz), origin_(origin), voxelSize_(voxelSize)
{
    assert(nx > 0 && ny > 0 && nz > 0);
    data_.assign(static_cast<size_t>(nx) * ny * nz, initVal);
}

Vec3f SDFGrid::Gradient(int i, int j, int k) const
{
    const float inv2 = 0.5f / voxelSize_;

    float dx = (i+1 < nx_ && i-1 >= 0)
               ? (At(i+1,j,k) - At(i-1,j,k)) * inv2
               : (i+1 < nx_  ? (At(i+1,j,k) - At(i,j,k)) / voxelSize_
                              : (At(i,j,k) - At(i-1,j,k)) / voxelSize_);

    float dy = (j+1 < ny_ && j-1 >= 0)
               ? (At(i,j+1,k) - At(i,j-1,k)) * inv2
               : (j+1 < ny_  ? (At(i,j+1,k) - At(i,j,k)) / voxelSize_
                              : (At(i,j,k) - At(i,j-1,k)) / voxelSize_);

    float dz = (k+1 < nz_ && k-1 >= 0)
               ? (At(i,j,k+1) - At(i,j,k-1)) * inv2
               : (k+1 < nz_  ? (At(i,j,k+1) - At(i,j,k)) / voxelSize_
                              : (At(i,j,k) - At(i,j,k-1)) / voxelSize_);

    return {dx, dy, dz};
}

void SDFGrid::CsgUnion(const SDFGrid& b)
{
    assert(nx_ == b.nx_ && ny_ == b.ny_ && nz_ == b.nz_);
    csg_union_inplace(data_.data(), b.data_.data(), nx_*ny_*nz_);
}

void SDFGrid::CsgIntersection(const SDFGrid& b)
{
    assert(nx_ == b.nx_ && ny_ == b.ny_ && nz_ == b.nz_);
    csg_intersection_inplace(data_.data(), b.data_.data(), nx_*ny_*nz_);
}

void SDFGrid::CsgDifference(const SDFGrid& b)
{
    assert(nx_ == b.nx_ && ny_ == b.ny_ && nz_ == b.nz_);
    csg_difference_inplace(data_.data(), b.data_.data(), nx_*ny_*nz_);
}

} // namespace clay::Geometry
