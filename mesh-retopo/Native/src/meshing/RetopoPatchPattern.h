#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace clay::retopo {

// Geometry-independent disk connectivity. Sides include both corner endpoints
// and follow one consistent boundary orientation. Interior IDs are local too.
struct RetopoPatchPattern {
    int                             vertexCount = 0;
    std::vector<std::array<int, 4>> quads;
    std::vector<std::vector<int>>   sides;
    std::string                     error;
    bool                            IsValid() const { return error.empty() && !quads.empty(); }
};

// Independent implementation of the patterns, edge-flow insertion and padding
// construction in Takayama et al., Pattern-Based Quadrangulation (SGP 2014).
// Preserves all prescribed positive counts; an odd perimeter cannot be all quad.
RetopoPatchPattern BuildRetopoPatchPattern(const std::vector<int>& sideCounts);

// Visit feasible rotations/reflections in each seed family, preferring maximum
// padding and fewer singularities. Stop when the consumer accepts an embedding.
// Candidates are materialized one at a time; boundary counts never change.
bool VisitRetopoPatchPatterns(const std::vector<int>&                               sideCounts,
                              const std::function<bool(const RetopoPatchPattern&)>& accept, std::string& error);

} // namespace clay::retopo
