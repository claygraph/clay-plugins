#pragma once

/**
 * Clay Graph Geometry Engine — SDFGrid.h
 *
 * Dense 3D signed-distance grid stored as a contiguous float array.
 */

#include "GeomMath.h"
#include <vector>
#include <cassert>

namespace clay::Geometry {

class SDFGrid {
public:
    SDFGrid() = default;

    SDFGrid(int nx, int ny, int nz,
            Vec3f origin, float voxelSize,
            float initVal = FLT_MAX);

    int   Nx() const { return nx_; }
    int   Ny() const { return ny_; }
    int   Nz() const { return nz_; }
    int   TotalPoints() const { return nx_ * ny_ * nz_; }
    float VoxelSize() const   { return voxelSize_; }
    Vec3f Origin()    const   { return origin_; }
    bool  Empty()     const   { return data_.empty(); }

    Vec3f PointPos(int i, int j, int k) const {
        return {origin_.x + i*voxelSize_,
                origin_.y + j*voxelSize_,
                origin_.z + k*voxelSize_};
    }

    float& At(int i, int j, int k) {
        return data_[static_cast<size_t>(i)*ny_*nz_ + static_cast<size_t>(j)*nz_ + static_cast<size_t>(k)];
    }
    float At(int i, int j, int k) const {
        return data_[static_cast<size_t>(i)*ny_*nz_ + static_cast<size_t>(j)*nz_ + static_cast<size_t>(k)];
    }

    float*       Data()       { return data_.data(); }
    const float* Data() const { return data_.data(); }

    Vec3f Gradient(int i, int j, int k) const;

    void CsgUnion       (const SDFGrid& b);
    void CsgIntersection(const SDFGrid& b);
    void CsgDifference  (const SDFGrid& b);

private:
    int   nx_ = 0, ny_ = 0, nz_ = 0;
    Vec3f origin_;
    float voxelSize_ = 1.f;
    std::vector<float> data_;
};

} // namespace clay::Geometry
