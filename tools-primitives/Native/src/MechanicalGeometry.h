#pragma once

#include "PrimitiveGenerator.h"

#include <map>
#include <string>
#include <vector>

namespace clay::primitives {

class MechanicalGeometry {
public:
    using Parameters = std::map<std::string, float>;
    static PrimitiveGenerator::PrimitiveMeshData Generate(
        const std::string& type,
        const Parameters& parameters,
        const std::vector<float>& pathPoints = {});
};

} // namespace clay::primitives
