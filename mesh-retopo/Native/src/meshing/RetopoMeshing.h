#pragma once

#include "RetopoMathTypes.h"
#include "tool/RetopoTypes.h"
#include "tool/RetopoSurfaceProjector.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace clay::retopo {

class RetopoSurfaceProjector;

struct RetopoMeshSettings {
    float                edgeLength      = 0.05f;
    int                  relaxIterations = 8;
    float                relaxStrength   = 0.35f;
    float                depthBias       = 0.0006f;
    RetopoResolutionMode resolutionMode  = RetopoResolutionMode::Uniform;
    float                surfaceError    = 0.005f;
    float                minEdgeLength   = 0.0f;
    float                maxEdgeLength   = 0.0f;
    RetopoSolverMode     solverMode      = RetopoSolverMode::ManualPatch;
    float                adaptiveDensity = 0.65f;
    float                guideStrength   = 0.85f;
};

double EstimateRetopoSegmentDivisions(const Segment& segment, const RetopoMeshSettings& settings);

struct RetopoMeshVertexBinding {
    VertexId existingVertex;
    EdgeId   boundaryEdge;
    float    boundaryEdgeT = 0.0f;

    bool HasBinding() const { return existingVertex.IsValid() || boundaryEdge.IsValid(); }
};

struct RetopoSegmentSample {
    SurfacePoint            point;
    RetopoMeshVertexBinding binding;
    bool                    locked = false;
};

struct RetopoSegmentSamplePlan {
    int                              segmentId = -1;
    std::vector<RetopoSegmentSample> samples;

    int DivisionCount() const { return samples.size() > 1u ? static_cast<int>(samples.size()) - 1 : 1; }
};

std::unordered_map<int, RetopoSegmentSamplePlan> BuildRetopoSegmentSamplePlans(MeshingGuideView          guides,
                                                                               const RetopoMeshSettings& settings);

enum class RetopoMeshStatusSeverity { Info, Warning, Error };

struct RetopoMeshPole {
    int  vertexIndex    = -1;
    int  valence        = 0;
    int  patchId        = -1; // Authoring PatchFace ID owning this interior pole, or -1 for guide-junction poles.
    Vec3 world          = {0.0f, 0.0f, 0.0f};
    Vec3 normal         = {0.0f, 1.0f, 0.0f};
    bool isPinnedTarget = false;
    bool draggable      = false;
};

struct RetopoMeshBuildResult {
    std::vector<Vec3>                    vertices;
    std::vector<RetopoMeshVertexBinding> vertexBindings;
    std::vector<std::vector<int>>        faces;
    std::vector<int>                     facePatchIds;
    std::vector<RetopoMeshPole>          poles;
    // Resolved output counts, including Auto parity/refinement, by authored guide.
    std::unordered_map<int, int> guideDivisions;
    std::vector<Vec3>            previewFillVerts;
    std::vector<int>             previewFillPatchIds;
    std::vector<Vec3>            previewWireVerts;
    int                          patchCount             = 0;
    int                          unsupportedRegionCount = 0;
    bool                         divisionsConflict      = false;
    int                          patternPatchCount      = 0;
    std::string                  status;
    RetopoMeshStatusSeverity     statusSeverity = RetopoMeshStatusSeverity::Info;

    bool HasMesh() const { return !vertices.empty() && !faces.empty() && patchCount > 0; }
};

class RetopoMesher {
public:
    static RetopoMeshBuildResult Build(MeshingGuideView guides, const RetopoSurfaceProjector& projector,
                                       const RetopoMeshSettings&                settings,
                                       RetopoSurfaceProjector::PatchChartBatch* charts = nullptr);
};

} // namespace clay::retopo
