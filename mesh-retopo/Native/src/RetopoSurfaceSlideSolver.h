#pragma once

#include "RetopoMathTypes.h"

#include <array>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace clay::retopo {

class RetopoMeshIndex;

struct SurfaceSlideSolverSettings {
    float supportRings = 4.0f;
    float maxSolverVertices = 12000.0f;
    float maxSubsteps = 32.0f;
    float iterationsPerSubstep = 5.0f;
    float surfaceWalkCrossingLimit = 64.0f;
    float maxSubstepRestScale = 0.5f;
    float maxSurfaceStepRestScale = 0.25f;
    float fieldSmoothingIterations = 3.0f;
    float fieldSmoothingStrength = 0.35f;
    float fieldSmoothingPreserve = 1.0f;
    float fieldSmoothingCurvatureFalloff = 0.0f;
    float goalStiffness = 0.55f;
    float edgeTensionStiffness = 0.80f;
    float edgeCompressionBarrierRatio = 0.55f;
    float edgeCompressionBarrierStiffness = 0.35f;
    float compressionRampStart = 0.03f;
    float compressionRampEnd = 0.28f;
    float compressionLaplacianStiffness = 0.8f;
    float angleStiffness = 0.22f;
    float motionLaplacianStiffness = 0.8f;
};

struct SurfaceSlideParticleInput {
    int id = -1;
    Vec3 localPosition;
    float weight = 0.0f;
    bool output = true;
    bool pinned = false;
    int denseFaceHint = -1;
    int fieldDenseVertex = -1;
    Vec3 localNormalHint{};
};

struct SurfaceSlideEdgeInput {
    int a = -1;
    int b = -1;
    float restLength = 0.0f;
};

struct SurfaceSlideTriangleInput {
    int v[3] = {-1, -1, -1};
    float restEdgeLength[3] = {0.0f, 0.0f, 0.0f};
    float restPerimeter = 0.0f;
};

struct SurfaceSlideLineConstraintInput {
    int particleId = -1;
    Vec3 localOrigin;
    Vec3 localNormal = {1.0f, 0.0f, 0.0f};
    float stiffness = 1.0f;
};

struct SurfaceSlideBuildInput {
    const RetopoMeshIndex* surfaceIndex = nullptr;
    int seedDenseFace = -1;
    Vec3 seedLocalPoint;
    std::span<const SurfaceSlideParticleInput> particles;
    std::span<const SurfaceSlideEdgeInput> edges;
    std::span<const SurfaceSlideTriangleInput> triangles;
    std::span<const SurfaceSlideLineConstraintInput> lineConstraints;
    std::span<const int> supportDenseVertices;
    std::span<const int> supportDenseFaces;
    SurfaceSlideSolverSettings settings;
    bool addDenseMeshConstraints = false;
};

struct SurfaceSlideWalkStats {
    double walkCalls = 0.0;
    double walkSteps = 0.0;
    double clampedWalks = 0.0;
    double substeps = 0.0;
    double iterations = 0.0;
};

struct SurfaceSlideParticleOutput {
    int id = -1;
    Vec3 localPosition;
    Vec3 localNormal = {0.0f, 0.0f, 1.0f};
    int denseFace = -1;
    bool output = false;
};

class SurfaceSlideSolver {
public:
    struct SurfaceState {
        int triangle = -1;
        std::array<float, 3> bary{1.0f, 0.0f, 0.0f};
    };

    struct SurfaceTriangle {
        int denseFace = -1;
        int sourceTriangle = -1;
        int vertices[3] = {-1, -1, -1};
        Vec3 local[3];
        int neighbors[3] = {-1, -1, -1};
    };

    bool Build(const SurfaceSlideBuildInput& input);
    void Solve(Vec3 localDelta, SurfaceSlideWalkStats& stats);
    bool PrepareCurveDeformation();
    bool SolveCurveEndpoints(Vec3 first, int firstDenseFace,
                             Vec3 last, int lastDenseFace,
                             SurfaceSlideWalkStats& stats);
    void Clear();

    bool Empty() const { return outputParticleCount_ == 0u; }
    size_t OutputParticleCount() const { return outputParticleCount_; }
    void AppendOutputs(std::vector<SurfaceSlideParticleOutput>& out) const;

private:
    struct SolverParticle {
        int id = -1;
        int fieldDenseVertex = -1;
        Vec3 originalPos;
        float grabWeight = 0.0f;
        float restIncidentLengthSum = 0.0f;
        bool output = false;
        bool pinned = false;
        SurfaceState originalState;
        SurfaceState state;
        Vec3 currentPos;
        uint32_t fieldTriangleOffset = 0u;
        uint32_t fieldTriangleCount = 0u;
        Vec3 fieldNormal = {0.0f, 0.0f, 1.0f};
    };

    struct SolverEdge {
        int a = -1;
        int b = -1;
        float restLength = 0.0f;
    };

    struct SolverTriangle {
        int v[3] = {-1, -1, -1};
        float restEdgeLength[3] = {0.0f, 0.0f, 0.0f};
        float restPerimeter = 0.0f;
    };

    struct SolverLineConstraint {
        int particle = -1;
        Vec3 localOrigin;
        Vec3 localNormal = {1.0f, 0.0f, 0.0f};
        float stiffness = 1.0f;
    };

    struct SurfaceEdgeRef {
        int triangle = -1;
        int edge = -1;
    };

    struct CurveStencil {
        std::array<int, 3> indices{};
        std::array<double, 3> coefficients{};
        double weight = 0.0;
    };

    float SolverSetting(float value, float fallback) const;
    float PositiveSolverSetting(float value, float fallback) const;
    int SolverCount(float value, float fallback, int minValue, int maxValue) const;
    int SupportRings() const;
    size_t MaxSolverVertices() const;
    int MaxSubsteps() const;
    int IterationsPerSubstep() const;
    int SurfaceWalkCrossingLimit() const;
    int FieldSmoothingIterations() const;
    float CompressionRamp(float compression) const;

    bool HasSurfaceData() const;
    bool BuildSurfacePatch(std::span<const int> supportDenseVertices,
                           std::span<const int> supportDenseFaces,
                           int seedDenseFace);
    bool EnsureSurfaceFace(int denseFace);
    int FindSeedSurfaceTriangle(int seedFace, Vec3 seedLocalPoint) const;
    bool BuildTransportField(int seedFace, Vec3 seedLocalPoint);
    void SmoothTransportField();
    bool NormalizeTransportBasis(int triangle, Vec3& u, Vec3& v) const;
    Vec3 TransportVectorAcrossEdge(Vec3 value,
                                   Vec3 parentNormal,
                                   Vec3 childNormal,
                                   Vec3 edgeDir) const;
    float FieldSmoothingCurvatureWeight(Vec3 aNormal, Vec3 bNormal) const;

    bool FindInitialSurfaceStateForDenseVertex(int denseVertex, SurfaceState& out) const;
    bool FindClosestSurfaceState(Vec3 localPoint, int denseFaceHint, SurfaceState& out) const;
    void AssignParticleFieldFan(SolverParticle& particle);
    void AddSolverEdgeByIndex(int a, int b, float restLength);
    void AddSolverTriangleByIndex(int a, int b, int c,
                                  const float* restEdgeLength, float restPerimeter);
    void BuildInputEdges(std::span<const SurfaceSlideEdgeInput> edges);
    void BuildInputTriangles(std::span<const SurfaceSlideTriangleInput> triangles);
    void BuildInputLineConstraints(std::span<const SurfaceSlideLineConstraintInput> constraints);
    void BuildDenseMeshEdges();
    void BuildDenseMeshTriangles();

    Vec3 EvaluateState(const SurfaceState& state) const;
    Vec3 StateNormal(const SurfaceState& state) const;
    bool WalkSingleStep(SurfaceState& state, Vec3 correction, SurfaceSlideWalkStats& stats);
    void ApplySurfaceCorrection(SolverParticle& particle, Vec3 correction, SurfaceSlideWalkStats& stats);
    void ResetSolverStates();
    int ComputeSubsteps(Vec3 localDelta) const;
    Vec3 SeedTangentDelta(Vec3 localDelta) const;
    Vec3 FieldVectorForTriangle(int triangle, float seedCoeffU, float seedCoeffV) const;
    bool ParticleFanContainsTriangle(const SolverParticle& particle, int triangle) const;
    Vec3 ParticleFanFieldVector(const SolverParticle& particle, float seedCoeffU, float seedCoeffV) const;
    Vec3 FieldVectorForParticleState(size_t solverParticleIndex, int triangle,
                                     float seedCoeffU, float seedCoeffV) const;
    bool WalkStateAlongParticleField(size_t solverParticleIndex, SurfaceState& state,
                                     float seedCoeffU, float seedCoeffV, float distanceScale,
                                     SurfaceSlideWalkStats& stats);
    void BuildGoalTargets(float seedCoeffU, float seedCoeffV, SurfaceSlideWalkStats& stats);
    void ApplyGoalConstraints(float seedCoeffU, float seedCoeffV, SurfaceSlideWalkStats& stats);
    void ApplyEdgeConstraints(SurfaceSlideWalkStats& stats);
    void ApplyLineConstraints(SurfaceSlideWalkStats& stats);
    void UpdateCompressionWeights();
    void ApplyCompressionLaplacian(SurfaceSlideWalkStats& stats);
    void ApplyMotionLaplacian(SurfaceSlideWalkStats& stats);
    void ApplyAngleEdgeConstraint(int aIndex, int bIndex, float targetLength, float weight,
                                  SurfaceSlideWalkStats& stats);
    void ApplyAngleConstraints(SurfaceSlideWalkStats& stats);

    const RetopoMeshIndex* surfaceIndex_ = nullptr;
    SurfaceSlideSolverSettings settings_;
    std::vector<SolverParticle> solverParticles_;
    std::vector<SolverEdge> solverEdges_;
    std::vector<SolverTriangle> solverTriangles_;
    std::vector<SolverLineConstraint> solverLineConstraints_;
    std::unordered_map<int, int> solverIndexById_;
    std::unordered_map<int, int> solverIndexByDense_;
    std::vector<SurfaceTriangle> surfaceTriangles_;
    std::unordered_map<int, int> surfaceFaceLookup_;
    std::unordered_map<int, int> sourceTriangleLookup_;
    std::unordered_map<uint64_t, SurfaceEdgeRef> surfaceEdgeLookup_;
    std::vector<Vec3> transportedBasisU_;
    std::vector<Vec3> transportedBasisV_;
    std::vector<uint8_t> transportVisited_;
    std::vector<Vec3> originalTransportedBasisU_;
    std::vector<Vec3> originalTransportedBasisV_;
    std::vector<Vec3> smoothedTransportBasisU_;
    std::vector<Vec3> smoothedTransportBasisV_;
    std::vector<int> particleFieldTriangles_;
    std::vector<float> particleFieldTriangleWeights_;
    std::vector<Vec3> goalPositions_;
    std::vector<uint8_t> goalActive_;
    std::vector<Vec3> goalFanFields_;
    std::vector<float> currentIncidentLengthSums_;
    std::vector<float> compressionWeights_;
    std::vector<Vec3> laplacianSums_;
    std::vector<int> laplacianCounts_;
    std::unordered_set<uint64_t> solverEdgeKeys_;
    size_t outputParticleCount_ = 0u;
    int seedSurfaceTriangle_ = -1;
    float averageRestEdgeLength_ = 0.01f;
    float maxSurfaceStep_ = 0.0025f;

    std::vector<CurveStencil> curveStencils_;
    std::vector<std::array<double, 3>> curveFactor_;
    std::vector<double> curveArc_;
    std::vector<Vec3> curveGradient_;
    std::vector<Vec3> curveDirection_;
    std::vector<SurfaceState> curveSavedStates_;
    float curveLength_ = 0.0f;
    bool extendSurfacePatch_ = false;
};

bool TryReadDensePosition(std::span<const float> positions,
                          int denseVertex,
                          Vec3& out);

} // namespace clay::retopo
