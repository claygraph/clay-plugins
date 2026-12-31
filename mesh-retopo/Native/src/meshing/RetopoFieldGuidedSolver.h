#pragma once

#include "meshing/RetopoMeshing.h"
#include "tool/RetopoTypes.h"

#include <string>
#include <vector>

struct ClayCommandContext;

namespace clay::retopo {

struct FieldGuidedSolverInput {
    std::vector<float>            vertices; // 3 * V world-space positions
    std::vector<std::vector<int>> faces;    // Original polygon faces (tris/quads/ngons)
    std::string                   objectId; // Optional reference mesh object path
    MeshingGuideView              guides;   // Authored Flow Guides (!hardEdge) and Hard Edges (hardEdge)
    RetopoMeshSettings            settings; // edgeLength, adaptiveDensity, guideStrength, relaxIterations, relaxStrength
};

// Pure-geometry Field-Guided Auto-Retopo entry point.
RetopoMeshBuildResult BuildFieldGuidedRetopoMeshFromRaw(const FieldGuidedSolverInput& input);

// Scene-integrated entry point used by RetopoTool & mesh.bakeRetopo.
RetopoMeshBuildResult BuildFieldGuidedRetopoMesh(
    const std::vector<std::string>& referenceMeshIds,
    MeshingGuideView guides,
    const RetopoMeshSettings& settings,
    ClayCommandContext* cmdCtx = nullptr);

} // namespace clay::retopo
