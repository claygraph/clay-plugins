#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace clay::Geometry {

// Preserve six-connected exterior reachability, visiting contiguous Z runs
// instead of retaining and decoding a queue entry for every exterior voxel.
inline void FillSdfInterior(float* values, int nx, int ny, int nz, float interiorValue) {
    if (nx <= 0 || ny <= 0 || nz <= 0)
        return;
    const int rowCount = nx * ny;
    const size_t total = static_cast<size_t>(rowCount) * nz;
    std::vector<uint8_t> visited(total, 0);
    struct Span { int row, lo, hi; };
    std::vector<Span> pending;

    const auto scan = [&](int row, int lo, int hi) {
        const size_t base = static_cast<size_t>(row) * nz;
        const auto available = [&](int z) {
            return !visited[base + z] && !(values[base + z] <= 0.f);
        };
        int z = lo;
        const auto rowBegin = visited.begin() + base;
        const auto scanEnd = rowBegin + hi + 1;
        while (z <= hi) {
            // Byte search can skip entire classified runs using the standard
            // library's vectorized implementation. Cache barriers as classified
            // too: their non-positive values are never modified below.
            const auto next = std::find(rowBegin + z, scanEnd, uint8_t{0});
            if (next == scanEnd) break;
            z = static_cast<int>(next - rowBegin);
            if (values[base + z] <= 0.f) {
                visited[base + z] = 1;
                ++z;
                continue;
            }
            int first = z;
            int last = z;
            while (first > 0 && available(first - 1)) --first;
            while (last + 1 < nz && available(last + 1)) ++last;
            std::fill(visited.begin() + base + first,
                      visited.begin() + base + last + 1, uint8_t{1});
            pending.push_back({row, first, last});
            z = last + 1;
        }
    };

    // All six faces remain seeds, including positive boundary runs separated
    // by zero/negative barriers. No assumption about a padded boundary is needed.
    for (int row = 0; row < rowCount; ++row) {
        const int x = row / ny;
        const int y = row % ny;
        if (x == 0 || x == nx - 1 || y == 0 || y == ny - 1) {
            scan(row, 0, nz - 1);
        } else {
            scan(row, 0, 0);
            scan(row, nz - 1, nz - 1);
        }
    }
    while (!pending.empty()) {
        const Span span = pending.back();
        pending.pop_back();
        const int y = span.row % ny;
        if (span.row >= ny) scan(span.row - ny, span.lo, span.hi);
        if (span.row + ny < rowCount) scan(span.row + ny, span.lo, span.hi);
        if (y > 0) scan(span.row - 1, span.lo, span.hi);
        if (y + 1 < ny) scan(span.row + 1, span.lo, span.hi);
    }
    for (size_t index = 0; index < total; ++index) {
        if (!visited[index] && values[index] > 0.f)
            values[index] = interiorValue;
    }
}

} // namespace clay::Geometry
