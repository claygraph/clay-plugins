#pragma once

#include "meshing/RetopoSurfaceChart.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace clay::retopo::detail {
inline bool Finite(Vec3 p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
using Edge = std::pair<int, int>;
inline Edge Key(int a, int b) {
    return std::minmax(a, b);
}
inline double Cross(RetopoUV a, RetopoUV b, RetopoUV c) {
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}
inline Vec3 AreaVector(const std::vector<Vec3>& points, const std::vector<int>& face) {
    const Vec3 origin = points[face[0]];
    Vec3       area{};
    for (size_t i = 1; i + 1 < face.size(); ++i)
        area += (points[face[i]] - origin).Cross(points[face[i + 1]] - origin);
    return area;
}
bool SolveDisk(std::vector<RetopoUV>& uv, const std::vector<std::map<int, double>>& graph,
               const std::vector<bool>& fixed);
} // namespace clay::retopo::detail
