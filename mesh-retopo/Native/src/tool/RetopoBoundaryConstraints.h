#pragma once

#include "tool/RetopoTypes.h"

#include <vector>

namespace clay::retopo {

class RetopoMeshIndex;

std::vector<BoundaryConstraint> ExtractBoundaryConstraints(
    const RetopoMeshIndex& mesh, const std::vector<FaceId>& excludedFaces = {});

} // namespace clay::retopo
