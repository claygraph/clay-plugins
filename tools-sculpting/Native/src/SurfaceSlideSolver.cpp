#include "SurfaceSlideSolver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace clay::sculpting {

namespace {

constexpr float kInsideEpsilon = 1.0e-5f;
constexpr SurfaceSlideSolverSettings kDefaultSurfaceSlideSolverSettings;

uint64_t DenseEdgeKey(int a, int b) noexcept {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(lo) << 32u) | hi;
}

bool Barycentric3D(const Vec3& p,
                   const Vec3& a,
                   const Vec3& b,
                   const Vec3& c,
                   std::array<float, 3>& bary) noexcept {
    const Vec3 v0 = b - a;
    const Vec3 v1 = c - a;
    const Vec3 v2 = p - a;
    const float d00 = v0.Dot(v0);
    const float d01 = v0.Dot(v1);
    const float d11 = v1.Dot(v1);
    const float d20 = v2.Dot(v0);
    const float d21 = v2.Dot(v1);
    const float denom = d00 * d11 - d01 * d01;
    if (std::fabs(denom) <= 1.0e-12f)
        return false;

    const float v = (d11 * d20 - d01 * d21) / denom;
    const float w = (d00 * d21 - d01 * d20) / denom;
    bary[0] = 1.0f - v - w;
    bary[1] = v;
    bary[2] = w;
    return std::isfinite(bary[0]) && std::isfinite(bary[1]) && std::isfinite(bary[2]);
}

bool PointInBarycentric(const std::array<float, 3>& bary, float epsilon) noexcept {
    return bary[0] >= -epsilon && bary[1] >= -epsilon && bary[2] >= -epsilon;
}

void NormalizeBarycentric(std::array<float, 3>& bary) noexcept {
    bary[0] = std::max(0.0f, bary[0]);
    bary[1] = std::max(0.0f, bary[1]);
    bary[2] = std::max(0.0f, bary[2]);
    const float sum = bary[0] + bary[1] + bary[2];
    if (sum > 1.0e-8f) {
        bary[0] /= sum;
        bary[1] /= sum;
        bary[2] /= sum;
    } else {
        bary = {1.0f, 0.0f, 0.0f};
    }
}

std::array<float, 3> ClosestTriangleBarycentric3D(const Vec3& p,
                                                  const Vec3& a,
                                                  const Vec3& b,
                                                  const Vec3& c) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const float d1 = ab.Dot(ap);
    const float d2 = ac.Dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f)
        return {1.0f, 0.0f, 0.0f};

    const Vec3 bp = p - b;
    const float d3 = ab.Dot(bp);
    const float d4 = ac.Dot(bp);
    if (d3 >= 0.0f && d4 <= d3)
        return {0.0f, 1.0f, 0.0f};

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        return {1.0f - v, v, 0.0f};
    }

    const Vec3 cp = p - c;
    const float d5 = ab.Dot(cp);
    const float d6 = ac.Dot(cp);
    if (d6 >= 0.0f && d5 <= d6)
        return {0.0f, 0.0f, 1.0f};

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        return {1.0f - w, 0.0f, w};
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return {0.0f, 1.0f - w, w};
    }

    const float sum = va + vb + vc;
    if (std::fabs(sum) <= 1.0e-20f)
        return {1.0f, 0.0f, 0.0f};
    const float denom = 1.0f / sum;
    const float v = vb * denom;
    const float w = vc * denom;
    return {1.0f - v - w, v, w};
}

Vec3 TriangleNormal(const SurfaceSlideSolver::SurfaceTriangle& tri) noexcept {
    const Vec3 normal = (tri.local[1] - tri.local[0]).Cross(tri.local[2] - tri.local[0]);
    return normal.LengthSq() > 1.0e-12f ? normal.Normalized() : Vec3{0.0f, 0.0f, 1.0f};
}

float TriangleCornerAngle(const SurfaceSlideSolver::SurfaceTriangle& tri, int corner) noexcept {
    if (corner < 0 || corner >= 3)
        return 0.0f;

    const Vec3 center = tri.local[corner];
    Vec3 a = tri.local[(corner + 1) % 3] - center;
    Vec3 b = tri.local[(corner + 2) % 3] - center;
    const float aLen = a.Length();
    const float bLen = b.Length();
    if (aLen <= 1.0e-8f || bLen <= 1.0e-8f)
        return 0.0f;

    a /= aLen;
    b /= bLen;
    return std::acos(std::clamp(a.Dot(b), -1.0f, 1.0f));
}

int TriangleCornerForVertex(const SurfaceSlideSolver::SurfaceTriangle& tri,
                            int denseVertex) noexcept {
    for (int i = 0; i < 3; ++i) {
        if (tri.vertices[i] == denseVertex)
            return i;
    }
    return -1;
}

} // namespace

float SurfaceSlideSolver::SolverSetting(float value, float fallback) const noexcept {
    return std::isfinite(value) ? value : fallback;
}

float SurfaceSlideSolver::PositiveSolverSetting(float value, float fallback) const noexcept {
    if (!std::isfinite(value))
        return fallback;
    return std::max(value, 1.0e-5f);
}

int SurfaceSlideSolver::SolverCount(float value,
                                    float fallback,
                                    int minValue,
                                    int maxValue) const noexcept {
    const float source = std::isfinite(value) ? value : fallback;
    const int rounded = static_cast<int>(std::lround(source));
    return std::clamp(rounded, minValue, maxValue);
}

int SurfaceSlideSolver::SupportRings() const noexcept {
    return SolverCount(settings_.supportRings,
                       kDefaultSurfaceSlideSolverSettings.supportRings,
                       1,
                       1024);
}

int SurfaceSlideSolver::MaxSubsteps() const noexcept {
    return SolverCount(settings_.maxSubsteps,
                       kDefaultSurfaceSlideSolverSettings.maxSubsteps,
                       1,
                       4096);
}

int SurfaceSlideSolver::IterationsPerSubstep() const noexcept {
    return SolverCount(settings_.iterationsPerSubstep,
                       kDefaultSurfaceSlideSolverSettings.iterationsPerSubstep,
                       0,
                       1024);
}

int SurfaceSlideSolver::SurfaceWalkCrossingLimit() const noexcept {
    return SolverCount(settings_.surfaceWalkCrossingLimit,
                       kDefaultSurfaceSlideSolverSettings.surfaceWalkCrossingLimit,
                       1,
                       100000);
}

int SurfaceSlideSolver::FieldSmoothingIterations() const noexcept {
    return SolverCount(settings_.fieldSmoothingIterations,
                       kDefaultSurfaceSlideSolverSettings.fieldSmoothingIterations,
                       0,
                       256);
}

float SurfaceSlideSolver::CompressionRamp(float compression) const noexcept {
    const float start = SolverSetting(settings_.compressionRampStart,
                                      kDefaultSurfaceSlideSolverSettings.compressionRampStart);
    const float end = SolverSetting(settings_.compressionRampEnd,
                                    kDefaultSurfaceSlideSolverSettings.compressionRampEnd);
    const float denom = end - start;
    if (std::fabs(denom) <= 1.0e-6f)
        return compression > start ? 1.0f : 0.0f;
    return std::clamp((compression - start) / denom, 0.0f, 1.0f);
}

bool SurfaceSlideSolver::HasSurfaceData() const noexcept {
    return surface_ &&
           surface_->IsValid() &&
           surface_->VertexCount() > 0u &&
           surface_->FaceCount() > 0u &&
           !surface_->TriIndices().empty() &&
           !surface_->TriToFace().empty();
}

bool SurfaceSlideSolver::Build(const SurfaceSlideBuildInput& input) {
    Clear();
    surface_ = input.surface;
    settings_ = input.settings;

    if (!HasSurfaceData() || input.particles.empty())
        return false;

    if (!BuildSurfacePatch(input.supportDenseVertices, input.seedDenseFace)) {
        Clear();
        return false;
    }

    if (!BuildTransportField(input.seedDenseFace, input.seedLocalPoint)) {
        Clear();
        return false;
    }

    solverParticles_.reserve(input.particles.size());
    solverIndexById_.reserve(input.particles.size());
    solverIndexByDense_.reserve(input.particles.size());
    particleFieldTriangles_.reserve(input.particles.size() * 6u);
    particleFieldTriangleWeights_.reserve(input.particles.size() * 6u);

    for (const SurfaceSlideParticleInput& particleInput : input.particles) {
        SurfaceState state;
        bool hasState = false;
        if (particleInput.fieldDenseVertex >= 0) {
            hasState = FindInitialSurfaceStateForDenseVertex(
                particleInput.fieldDenseVertex, state);
        }
        if (!hasState) {
            hasState = FindClosestSurfaceState(
                particleInput.localPosition, particleInput.denseFaceHint, state);
        }
        if (!hasState)
            continue;

        const int solverIndex = static_cast<int>(solverParticles_.size());
        solverIndexById_[particleInput.id] = solverIndex;
        if (particleInput.fieldDenseVertex >= 0)
            solverIndexByDense_[particleInput.fieldDenseVertex] = solverIndex;

        SolverParticle particle;
        particle.id = particleInput.id;
        particle.fieldDenseVertex = particleInput.fieldDenseVertex;
        particle.originalPos = EvaluateState(state);
        particle.grabWeight = std::clamp(particleInput.weight, 0.0f, 1.0f);
        particle.output = particleInput.output;
        particle.pinned = particleInput.pinned;
        particle.originalState = state;
        particle.state = state;
        particle.currentPos = particle.originalPos;
        AssignParticleFieldFan(particle);
        solverParticles_.push_back(particle);
        if (particle.output)
            ++outputParticleCount_;
    }

    if (outputParticleCount_ == 0u) {
        Clear();
        return false;
    }

    if (input.addDenseMeshConstraints) {
        BuildDenseMeshEdges();
        BuildDenseMeshTriangles();
    }

    if (solverEdges_.empty()) {
        averageRestEdgeLength_ = 0.01f;
    } else {
        double total = 0.0;
        for (const SolverEdge& edge : solverEdges_)
            total += static_cast<double>(edge.restLength);
        averageRestEdgeLength_ =
            static_cast<float>(total / static_cast<double>(solverEdges_.size()));
    }
    averageRestEdgeLength_ = std::max(averageRestEdgeLength_, 1.0e-4f);
    maxSurfaceStep_ = std::max(
        averageRestEdgeLength_ *
            PositiveSolverSetting(settings_.maxSurfaceStepRestScale,
                                  kDefaultSurfaceSlideSolverSettings.maxSurfaceStepRestScale),
        1.0e-5f);

    currentIncidentLengthSums_.resize(solverParticles_.size(), 0.0f);
    compressionWeights_.resize(solverParticles_.size(), 0.0f);
    laplacianSums_.resize(solverParticles_.size());
    laplacianCounts_.resize(solverParticles_.size(), 0);
    goalPositions_.resize(solverParticles_.size());
    goalActive_.resize(solverParticles_.size(), 0u);
    goalFanFields_.resize(solverParticles_.size());
    return true;
}

void SurfaceSlideSolver::Clear() {
    surface_ = nullptr;
    settings_ = SurfaceSlideSolverSettings{};
    solverParticles_.clear();
    solverEdges_.clear();
    solverTriangles_.clear();
    solverIndexById_.clear();
    solverIndexByDense_.clear();
    surfaceTriangles_.clear();
    surfaceFaceLookup_.clear();
    sourceTriangleLookup_.clear();
    surfaceEdgeLookup_.clear();
    transportedBasisU_.clear();
    transportedBasisV_.clear();
    transportVisited_.clear();
    originalTransportedBasisU_.clear();
    originalTransportedBasisV_.clear();
    smoothedTransportBasisU_.clear();
    smoothedTransportBasisV_.clear();
    particleFieldTriangles_.clear();
    particleFieldTriangleWeights_.clear();
    goalPositions_.clear();
    goalActive_.clear();
    goalFanFields_.clear();
    currentIncidentLengthSums_.clear();
    compressionWeights_.clear();
    laplacianSums_.clear();
    laplacianCounts_.clear();
    solverEdgeKeys_.clear();
    outputParticleCount_ = 0u;
    seedSurfaceTriangle_ = -1;
    averageRestEdgeLength_ = 0.01f;
    maxSurfaceStep_ = 0.0025f;
}

void SurfaceSlideSolver::AppendOutputs(std::vector<SurfaceSlideParticleOutput>& out) const {
    out.reserve(out.size() + outputParticleCount_);
    for (const SolverParticle& particle : solverParticles_) {
        if (!particle.output)
            continue;
        int denseFace = -1;
        Vec3 localNormal{0.0f, 0.0f, 1.0f};
        if (particle.state.triangle >= 0 &&
            static_cast<size_t>(particle.state.triangle) < surfaceTriangles_.size()) {
            const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(particle.state.triangle)];
            denseFace = tri.denseFace;
            localNormal = TriangleNormal(tri);
        }
        out.push_back({particle.id, particle.currentPos, localNormal, denseFace, true});
    }
}

bool SurfaceSlideSolver::BuildSurfacePatch(std::span<const int> supportDenseVertices,
                                           int seedDenseFace) {
    if (!surface_)
        return false;

    std::unordered_set<int> wantedFaces;
    wantedFaces.reserve(supportDenseVertices.size() * 4u + 16u);

    auto addFace = [&](int denseFace) {
        if (denseFace >= 0 && static_cast<size_t>(denseFace) < surface_->FaceCount())
            wantedFaces.insert(denseFace);
    };

    addFace(seedDenseFace);
    for (int denseVertex : supportDenseVertices) {
        for (int denseFace : surface_->VertexFaces(denseVertex)) {
            addFace(denseFace);
            for (int adjacent : surface_->AdjacentFaces(denseFace))
                addFace(adjacent);
        }
    }

    if (wantedFaces.empty())
        return false;

    surfaceTriangles_.reserve(wantedFaces.size() * 2u);
    surfaceFaceLookup_.reserve(wantedFaces.size());
    sourceTriangleLookup_.reserve(wantedFaces.size() * 2u);
    surfaceEdgeLookup_.reserve(wantedFaces.size() * 6u);

    for (int denseFace : wantedFaces)
        (void)EnsureSurfaceFace(denseFace);

    return !surfaceTriangles_.empty();
}

bool SurfaceSlideSolver::EnsureSurfaceFace(int denseFace) {
    if (!surface_ || denseFace < 0 || static_cast<size_t>(denseFace) >= surface_->FaceCount())
        return false;
    if (surfaceFaceLookup_.find(denseFace) != surfaceFaceLookup_.end())
        return true;

    const auto [triOffset, triCount] = surface_->FaceTriangleRange(denseFace);
    if (triCount <= 0)
        return false;

    const auto& triIndices = surface_->TriIndices();
    const size_t firstSurfaceTriangle = surfaceTriangles_.size();
    int added = 0;
    for (int sourceTri = triOffset; sourceTri < triOffset + triCount; ++sourceTri) {
        const size_t ti = static_cast<size_t>(sourceTri) * 3u;
        if (ti + 2u >= triIndices.size())
            continue;

        SurfaceTriangle tri;
        tri.denseFace = denseFace;
        tri.sourceTriangle = sourceTri;
        tri.vertices[0] = triIndices[ti + 0u];
        tri.vertices[1] = triIndices[ti + 1u];
        tri.vertices[2] = triIndices[ti + 2u];
        if (!surface_->TryReadOriginalPosition(tri.vertices[0], tri.local[0]) ||
            !surface_->TryReadOriginalPosition(tri.vertices[1], tri.local[1]) ||
            !surface_->TryReadOriginalPosition(tri.vertices[2], tri.local[2])) {
            continue;
        }
        if ((tri.local[1] - tri.local[0]).Cross(tri.local[2] - tri.local[0]).LengthSq() <= 1.0e-12f)
            continue;

        const int triIndex = static_cast<int>(surfaceTriangles_.size());
        surfaceTriangles_.push_back(tri);
        sourceTriangleLookup_[sourceTri] = triIndex;

        for (int edge = 0; edge < 3; ++edge) {
            const int a = tri.vertices[(edge + 1) % 3];
            const int b = tri.vertices[(edge + 2) % 3];
            const uint64_t key = DenseEdgeKey(a, b);
            const auto existing = surfaceEdgeLookup_.find(key);
            if (existing != surfaceEdgeLookup_.end()) {
                surfaceTriangles_[static_cast<size_t>(triIndex)].neighbors[edge] =
                    existing->second.triangle;
                if (existing->second.triangle >= 0 &&
                    static_cast<size_t>(existing->second.triangle) < surfaceTriangles_.size()) {
                    surfaceTriangles_[static_cast<size_t>(existing->second.triangle)]
                        .neighbors[existing->second.edge] = triIndex;
                }
            } else {
                surfaceEdgeLookup_[key] = {triIndex, edge};
            }
        }
        ++added;
    }

    if (added <= 0)
        return false;

    surfaceFaceLookup_[denseFace] = static_cast<int>(firstSurfaceTriangle);
    return true;
}

int SurfaceSlideSolver::FindSeedSurfaceTriangle(int seedFace,
                                                const Vec3& seedLocalPoint) const {
    int bestTriangle = -1;
    float bestDistanceSq = std::numeric_limits<float>::infinity();
    const auto testTriangle = [&](int triIndex, bool requireSeedFace) {
        if (triIndex < 0 || static_cast<size_t>(triIndex) >= surfaceTriangles_.size())
            return;
        const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(triIndex)];
        if (requireSeedFace && seedFace >= 0 && tri.denseFace != seedFace)
            return;
        std::array<float, 3> bary = ClosestTriangleBarycentric3D(
            seedLocalPoint, tri.local[0], tri.local[1], tri.local[2]);
        NormalizeBarycentric(bary);
        const Vec3 closest = tri.local[0] * bary[0] +
                             tri.local[1] * bary[1] +
                             tri.local[2] * bary[2];
        const float distSq = DistanceSq(closest, seedLocalPoint);
        if (distSq < bestDistanceSq) {
            bestDistanceSq = distSq;
            bestTriangle = triIndex;
        }
    };

    for (size_t i = 0; i < surfaceTriangles_.size(); ++i)
        testTriangle(static_cast<int>(i), true);
    if (bestTriangle >= 0)
        return bestTriangle;

    for (size_t i = 0; i < surfaceTriangles_.size(); ++i)
        testTriangle(static_cast<int>(i), false);
    return bestTriangle;
}

Vec3 SurfaceSlideSolver::TransportVectorAcrossEdge(const Vec3& value,
                                                   const Vec3& parentNormal,
                                                   Vec3 childNormal,
                                                   Vec3 edgeDir) const {
    if (edgeDir.LengthSq() <= 1.0e-12f)
        return ProjectOnPlane(value, childNormal);
    edgeDir = edgeDir.Normalized();
    if (childNormal.Dot(parentNormal) < 0.0f)
        childNormal = -childNormal;

    Vec3 parentSide = parentNormal.Cross(edgeDir);
    Vec3 childSide = childNormal.Cross(edgeDir);
    if (parentSide.LengthSq() <= 1.0e-12f || childSide.LengthSq() <= 1.0e-12f)
        return ProjectOnPlane(value, childNormal);

    parentSide = parentSide.Normalized();
    childSide = childSide.Normalized();
    return edgeDir * value.Dot(edgeDir) + childSide * value.Dot(parentSide);
}

float SurfaceSlideSolver::FieldSmoothingCurvatureWeight(const Vec3& aNormal,
                                                        const Vec3& bNormal) const {
    const float falloff = std::max(
        0.0f,
        SolverSetting(settings_.fieldSmoothingCurvatureFalloff,
                      kDefaultSurfaceSlideSolverSettings.fieldSmoothingCurvatureFalloff));
    if (falloff <= 1.0e-6f)
        return 1.0f;

    const float alignment = std::clamp(std::fabs(aNormal.Dot(bNormal)), 0.0f, 1.0f);
    return std::pow(alignment, falloff);
}

bool SurfaceSlideSolver::NormalizeTransportBasis(int triangle, Vec3& u, Vec3& v) const {
    if (triangle < 0 || static_cast<size_t>(triangle) >= surfaceTriangles_.size())
        return false;

    const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(triangle)];
    const Vec3 normal = TriangleNormal(tri);
    u = ProjectOnPlane(u, normal);
    if (u.LengthSq() <= 1.0e-12f && static_cast<size_t>(triangle) < transportedBasisU_.size())
        u = ProjectOnPlane(transportedBasisU_[static_cast<size_t>(triangle)], normal);
    if (u.LengthSq() <= 1.0e-12f)
        return false;
    u = u.Normalized();

    v = ProjectOnPlane(v, normal);
    v -= u * v.Dot(u);
    if (v.LengthSq() <= 1.0e-12f && static_cast<size_t>(triangle) < transportedBasisV_.size()) {
        v = ProjectOnPlane(transportedBasisV_[static_cast<size_t>(triangle)], normal);
        v -= u * v.Dot(u);
    }
    if (v.LengthSq() <= 1.0e-12f)
        v = normal.Cross(u);
    if (v.LengthSq() <= 1.0e-12f)
        return false;
    v = v.Normalized();
    return true;
}

void SurfaceSlideSolver::SmoothTransportField() {
    const int iterations = FieldSmoothingIterations();
    const float strength = SolverSetting(settings_.fieldSmoothingStrength,
                                         kDefaultSurfaceSlideSolverSettings.fieldSmoothingStrength);
    if (iterations <= 0 || strength <= 1.0e-6f)
        return;

    const float preserve = std::max(
        0.0f,
        SolverSetting(settings_.fieldSmoothingPreserve,
                      kDefaultSurfaceSlideSolverSettings.fieldSmoothingPreserve));

    originalTransportedBasisU_ = transportedBasisU_;
    originalTransportedBasisV_ = transportedBasisV_;
    smoothedTransportBasisU_.resize(surfaceTriangles_.size());
    smoothedTransportBasisV_.resize(surfaceTriangles_.size());

    for (int pass = 0; pass < iterations; ++pass) {
        smoothedTransportBasisU_ = transportedBasisU_;
        smoothedTransportBasisV_ = transportedBasisV_;

        for (size_t i = 0; i < surfaceTriangles_.size(); ++i) {
            if (static_cast<int>(i) == seedSurfaceTriangle_ ||
                i >= transportVisited_.size() ||
                transportVisited_[i] == 0u) {
                continue;
            }

            const SurfaceTriangle& tri = surfaceTriangles_[i];
            const Vec3 normal = TriangleNormal(tri);
            Vec3 accumU = transportedBasisU_[i];
            Vec3 accumV = transportedBasisV_[i];
            float weightSum = 1.0f;

            if (preserve > 1.0e-6f &&
                i < originalTransportedBasisU_.size() &&
                i < originalTransportedBasisV_.size()) {
                accumU += originalTransportedBasisU_[i] * preserve;
                accumV += originalTransportedBasisV_[i] * preserve;
                weightSum += preserve;
            }

            for (int edge = 0; edge < 3; ++edge) {
                const int neighbor = tri.neighbors[edge];
                if (neighbor < 0 ||
                    static_cast<size_t>(neighbor) >= surfaceTriangles_.size() ||
                    static_cast<size_t>(neighbor) >= transportVisited_.size() ||
                    transportVisited_[static_cast<size_t>(neighbor)] == 0u) {
                    continue;
                }

                const SurfaceTriangle& neighborTri =
                    surfaceTriangles_[static_cast<size_t>(neighbor)];
                const Vec3 neighborNormal = TriangleNormal(neighborTri);
                const float weight =
                    strength * FieldSmoothingCurvatureWeight(normal, neighborNormal);
                if (std::fabs(weight) <= 1.0e-8f)
                    continue;

                const Vec3 edgeDir =
                    tri.local[(edge + 2) % 3] - tri.local[(edge + 1) % 3];
                accumU += TransportVectorAcrossEdge(
                              transportedBasisU_[static_cast<size_t>(neighbor)],
                              neighborNormal, normal, edgeDir) * weight;
                accumV += TransportVectorAcrossEdge(
                              transportedBasisV_[static_cast<size_t>(neighbor)],
                              neighborNormal, normal, edgeDir) * weight;
                weightSum += weight;
            }

            if (std::fabs(weightSum) <= 1.0e-8f)
                continue;

            Vec3 u = accumU / weightSum;
            Vec3 v = accumV / weightSum;
            if (!NormalizeTransportBasis(static_cast<int>(i), u, v))
                continue;
            smoothedTransportBasisU_[i] = u;
            smoothedTransportBasisV_[i] = v;
        }

        transportedBasisU_.swap(smoothedTransportBasisU_);
        transportedBasisV_.swap(smoothedTransportBasisV_);
    }
}

bool SurfaceSlideSolver::BuildTransportField(int seedFace, const Vec3& seedLocalPoint) {
    seedSurfaceTriangle_ = FindSeedSurfaceTriangle(seedFace, seedLocalPoint);
    if (seedSurfaceTriangle_ < 0 ||
        static_cast<size_t>(seedSurfaceTriangle_) >= surfaceTriangles_.size()) {
        return false;
    }

    transportedBasisU_.assign(surfaceTriangles_.size(), Vec3{});
    transportedBasisV_.assign(surfaceTriangles_.size(), Vec3{});
    transportVisited_.assign(surfaceTriangles_.size(), 0u);

    const SurfaceTriangle& seedTri =
        surfaceTriangles_[static_cast<size_t>(seedSurfaceTriangle_)];
    const Vec3 seedNormal = TriangleNormal(seedTri);
    Vec3 seedU = ProjectOnPlane(seedTri.local[1] - seedTri.local[0], seedNormal);
    if (seedU.LengthSq() <= 1.0e-12f)
        seedU = ProjectOnPlane(seedTri.local[2] - seedTri.local[0], seedNormal);
    if (seedU.LengthSq() <= 1.0e-12f)
        return false;
    seedU = seedU.Normalized();
    Vec3 seedV = seedNormal.Cross(seedU);
    if (seedV.LengthSq() <= 1.0e-12f)
        return false;
    seedV = seedV.Normalized();

    transportedBasisU_[static_cast<size_t>(seedSurfaceTriangle_)] = seedU;
    transportedBasisV_[static_cast<size_t>(seedSurfaceTriangle_)] = seedV;
    transportVisited_[static_cast<size_t>(seedSurfaceTriangle_)] = 1u;

    std::vector<int> queue;
    queue.reserve(surfaceTriangles_.size());
    queue.push_back(seedSurfaceTriangle_);
    size_t cursor = 0;
    while (cursor < queue.size()) {
        const int triIndex = queue[cursor++];
        const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(triIndex)];
        const Vec3 parentNormal = TriangleNormal(tri);
        const Vec3 parentU = transportedBasisU_[static_cast<size_t>(triIndex)];
        const Vec3 parentV = transportedBasisV_[static_cast<size_t>(triIndex)];

        for (int edge = 0; edge < 3; ++edge) {
            const int next = tri.neighbors[edge];
            if (next < 0 ||
                static_cast<size_t>(next) >= surfaceTriangles_.size() ||
                transportVisited_[static_cast<size_t>(next)] != 0u) {
                continue;
            }

            const int edgeA = tri.vertices[(edge + 1) % 3];
            const int edgeB = tri.vertices[(edge + 2) % 3];
            const int cornerA = TriangleCornerForVertex(tri, edgeA);
            const int cornerB = TriangleCornerForVertex(tri, edgeB);
            if (cornerA < 0 || cornerB < 0)
                continue;

            const Vec3 edgeDir = tri.local[cornerB] - tri.local[cornerA];
            const SurfaceTriangle& child = surfaceTriangles_[static_cast<size_t>(next)];
            const Vec3 childNormal = TriangleNormal(child);
            Vec3 childU = TransportVectorAcrossEdge(parentU, parentNormal, childNormal, edgeDir);
            childU = ProjectOnPlane(childU, childNormal);
            if (childU.LengthSq() <= 1.0e-12f)
                continue;
            childU = childU.Normalized();

            Vec3 childV = TransportVectorAcrossEdge(parentV, parentNormal, childNormal, edgeDir);
            childV = ProjectOnPlane(childV, childNormal);
            childV -= childU * childV.Dot(childU);
            if (childV.LengthSq() <= 1.0e-12f)
                childV = childNormal.Cross(childU);
            if (childV.LengthSq() <= 1.0e-12f)
                continue;
            childV = childV.Normalized();

            transportedBasisU_[static_cast<size_t>(next)] = childU;
            transportedBasisV_[static_cast<size_t>(next)] = childV;
            transportVisited_[static_cast<size_t>(next)] = 1u;
            queue.push_back(next);
        }
    }

    SmoothTransportField();
    return true;
}

bool SurfaceSlideSolver::FindInitialSurfaceStateForDenseVertex(
    int denseVertex,
    SurfaceState& out) const {
    if (!surface_)
        return false;
    for (int denseFace : surface_->VertexFaces(denseVertex)) {
        const auto [triOffset, triCount] = surface_->FaceTriangleRange(denseFace);
        for (int sourceTri = triOffset; sourceTri < triOffset + triCount; ++sourceTri) {
            const auto found = sourceTriangleLookup_.find(sourceTri);
            if (found == sourceTriangleLookup_.end())
                continue;
            const int triIndex = found->second;
            if (triIndex < 0 || static_cast<size_t>(triIndex) >= surfaceTriangles_.size())
                continue;
            const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(triIndex)];
            for (int corner = 0; corner < 3; ++corner) {
                if (tri.vertices[corner] != denseVertex)
                    continue;
                out.triangle = triIndex;
                out.bary = {0.0f, 0.0f, 0.0f};
                out.bary[static_cast<size_t>(corner)] = 1.0f;
                return true;
            }
        }
    }
    return false;
}

bool SurfaceSlideSolver::FindClosestSurfaceState(const Vec3& localPoint,
                                                 int denseFaceHint,
                                                 SurfaceState& out) const {
    int bestTriangle = -1;
    std::array<float, 3> bestBary{1.0f, 0.0f, 0.0f};
    float bestDistanceSq = std::numeric_limits<float>::infinity();

    const auto testTriangle = [&](int triIndex, bool requireFaceHint) {
        if (triIndex < 0 || static_cast<size_t>(triIndex) >= surfaceTriangles_.size())
            return;
        const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(triIndex)];
        if (requireFaceHint && denseFaceHint >= 0 && tri.denseFace != denseFaceHint)
            return;
        std::array<float, 3> bary = ClosestTriangleBarycentric3D(
            localPoint, tri.local[0], tri.local[1], tri.local[2]);
        NormalizeBarycentric(bary);
        const Vec3 closest = tri.local[0] * bary[0] +
                             tri.local[1] * bary[1] +
                             tri.local[2] * bary[2];
        const float distSq = DistanceSq(closest, localPoint);
        if (distSq < bestDistanceSq) {
            bestTriangle = triIndex;
            bestBary = bary;
            bestDistanceSq = distSq;
        }
    };

    for (size_t i = 0; i < surfaceTriangles_.size(); ++i)
        testTriangle(static_cast<int>(i), true);
    if (bestTriangle < 0) {
        for (size_t i = 0; i < surfaceTriangles_.size(); ++i)
            testTriangle(static_cast<int>(i), false);
    }
    if (bestTriangle < 0)
        return false;

    out.triangle = bestTriangle;
    out.bary = bestBary;
    return true;
}

void SurfaceSlideSolver::AssignParticleFieldFan(SolverParticle& particle) {
    particle.fieldTriangleOffset = static_cast<uint32_t>(particleFieldTriangles_.size());
    particle.fieldTriangleCount = 0u;

    Vec3 normalSum{};
    if (surface_ && particle.fieldDenseVertex >= 0) {
        for (int denseFace : surface_->VertexFaces(particle.fieldDenseVertex)) {
            const auto [triOffset, triCount] = surface_->FaceTriangleRange(denseFace);
            for (int sourceTri = triOffset; sourceTri < triOffset + triCount; ++sourceTri) {
                const auto found = sourceTriangleLookup_.find(sourceTri);
                if (found == sourceTriangleLookup_.end())
                    continue;
                const int triIndex = found->second;
                if (triIndex < 0 || static_cast<size_t>(triIndex) >= surfaceTriangles_.size())
                    continue;

                const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(triIndex)];
                const int corner = TriangleCornerForVertex(tri, particle.fieldDenseVertex);
                if (corner < 0)
                    continue;

                float weight = TriangleCornerAngle(tri, corner);
                if (weight <= 1.0e-5f)
                    weight = 1.0f;

                particleFieldTriangles_.push_back(triIndex);
                particleFieldTriangleWeights_.push_back(weight);
                normalSum += TriangleNormal(tri) * weight;
                ++particle.fieldTriangleCount;
            }
        }
    }

    if (particle.fieldTriangleCount == 0u && particle.originalState.triangle >= 0) {
        particleFieldTriangles_.push_back(particle.originalState.triangle);
        particleFieldTriangleWeights_.push_back(1.0f);
        normalSum += StateNormal(particle.originalState);
        particle.fieldTriangleCount = 1u;
    }

    if (normalSum.LengthSq() > 1.0e-12f)
        particle.fieldNormal = normalSum.Normalized();
    else
        particle.fieldNormal = StateNormal(particle.originalState);
}

void SurfaceSlideSolver::AddSolverEdgeByIndex(int a, int b, float restLength) {
    if (a < 0 || b < 0 || a == b ||
        static_cast<size_t>(a) >= solverParticles_.size() ||
        static_cast<size_t>(b) >= solverParticles_.size()) {
        return;
    }

    const int idA = solverParticles_[static_cast<size_t>(a)].id;
    const int idB = solverParticles_[static_cast<size_t>(b)].id;
    const uint64_t key = DenseEdgeKey(idA, idB);
    if (!solverEdgeKeys_.insert(key).second)
        return;

    if (restLength <= 1.0e-8f) {
        restLength = Distance(
            solverParticles_[static_cast<size_t>(a)].originalPos,
            solverParticles_[static_cast<size_t>(b)].originalPos);
    }
    if (restLength <= 1.0e-8f)
        return;

    solverParticles_[static_cast<size_t>(a)].restIncidentLengthSum += restLength;
    solverParticles_[static_cast<size_t>(b)].restIncidentLengthSum += restLength;
    solverEdges_.push_back({a, b, restLength});
}

void SurfaceSlideSolver::AddSolverTriangleByIndex(int a,
                                                  int b,
                                                  int c,
                                                  const float* restEdgeLength,
                                                  float restPerimeter) {
    if (a < 0 || b < 0 || c < 0 || a == b || b == c || c == a ||
        static_cast<size_t>(a) >= solverParticles_.size() ||
        static_cast<size_t>(b) >= solverParticles_.size() ||
        static_cast<size_t>(c) >= solverParticles_.size()) {
        return;
    }

    SolverTriangle tri;
    tri.v[0] = a;
    tri.v[1] = b;
    tri.v[2] = c;
    if (restEdgeLength) {
        tri.restEdgeLength[0] = restEdgeLength[0];
        tri.restEdgeLength[1] = restEdgeLength[1];
        tri.restEdgeLength[2] = restEdgeLength[2];
    }
    if (tri.restEdgeLength[0] <= 1.0e-8f) {
        tri.restEdgeLength[0] = Distance(
            solverParticles_[static_cast<size_t>(a)].originalPos,
            solverParticles_[static_cast<size_t>(b)].originalPos);
    }
    if (tri.restEdgeLength[1] <= 1.0e-8f) {
        tri.restEdgeLength[1] = Distance(
            solverParticles_[static_cast<size_t>(b)].originalPos,
            solverParticles_[static_cast<size_t>(c)].originalPos);
    }
    if (tri.restEdgeLength[2] <= 1.0e-8f) {
        tri.restEdgeLength[2] = Distance(
            solverParticles_[static_cast<size_t>(c)].originalPos,
            solverParticles_[static_cast<size_t>(a)].originalPos);
    }
    tri.restPerimeter = restPerimeter > 1.0e-8f
        ? restPerimeter
        : (tri.restEdgeLength[0] + tri.restEdgeLength[1] + tri.restEdgeLength[2]);
    if (tri.restPerimeter <= 1.0e-8f)
        return;
    solverTriangles_.push_back(tri);
}

void SurfaceSlideSolver::BuildDenseMeshEdges() {
    if (!surface_)
        return;
    for (const SolverParticle& particle : solverParticles_) {
        if (particle.fieldDenseVertex < 0)
            continue;
        const auto aIt = solverIndexByDense_.find(particle.fieldDenseVertex);
        if (aIt == solverIndexByDense_.end())
            continue;
        for (int neighbor : surface_->VertexNeighbors(particle.fieldDenseVertex)) {
            const auto bIt = solverIndexByDense_.find(neighbor);
            if (bIt == solverIndexByDense_.end())
                continue;
            AddSolverEdgeByIndex(aIt->second, bIt->second, 0.0f);
        }
    }
}

void SurfaceSlideSolver::BuildDenseMeshTriangles() {
    for (const SurfaceTriangle& surfaceTri : surfaceTriangles_) {
        const auto aIt = solverIndexByDense_.find(surfaceTri.vertices[0]);
        const auto bIt = solverIndexByDense_.find(surfaceTri.vertices[1]);
        const auto cIt = solverIndexByDense_.find(surfaceTri.vertices[2]);
        if (aIt == solverIndexByDense_.end() ||
            bIt == solverIndexByDense_.end() ||
            cIt == solverIndexByDense_.end()) {
            continue;
        }

        const Vec3& a = solverParticles_[static_cast<size_t>(aIt->second)].originalPos;
        const Vec3& b = solverParticles_[static_cast<size_t>(bIt->second)].originalPos;
        const Vec3& c = solverParticles_[static_cast<size_t>(cIt->second)].originalPos;
        const float restEdgeLength[3] = {
            Distance(a, b),
            Distance(b, c),
            Distance(c, a)
        };
        AddSolverTriangleByIndex(
            aIt->second, bIt->second, cIt->second,
            restEdgeLength,
            restEdgeLength[0] + restEdgeLength[1] + restEdgeLength[2]);
    }
}

Vec3 SurfaceSlideSolver::EvaluateState(const SurfaceState& state) const {
    if (state.triangle < 0 || static_cast<size_t>(state.triangle) >= surfaceTriangles_.size())
        return {};
    const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(state.triangle)];
    return tri.local[0] * state.bary[0] +
           tri.local[1] * state.bary[1] +
           tri.local[2] * state.bary[2];
}

Vec3 SurfaceSlideSolver::StateNormal(const SurfaceState& state) const {
    if (state.triangle < 0 || static_cast<size_t>(state.triangle) >= surfaceTriangles_.size())
        return {0.0f, 0.0f, 1.0f};
    return TriangleNormal(surfaceTriangles_[static_cast<size_t>(state.triangle)]);
}

bool SurfaceSlideSolver::WalkSingleStep(SurfaceState& state,
                                        const Vec3& correction,
                                        SurfaceSlideWalkStats& stats) {
    constexpr float kMinStepSq = 1.0e-14f;
    const int maxCrossings = SurfaceWalkCrossingLimit();

    Vec3 remaining = correction;
    for (int crossing = 0; crossing < maxCrossings; ++crossing) {
        if (state.triangle < 0 || static_cast<size_t>(state.triangle) >= surfaceTriangles_.size()) {
            ++stats.clampedWalks;
            return false;
        }

        const SurfaceTriangle& tri = surfaceTriangles_[static_cast<size_t>(state.triangle)];
        const Vec3 normal = TriangleNormal(tri);
        const Vec3 tangent = ProjectOnPlane(remaining, normal);
        if (tangent.LengthSq() <= kMinStepSq)
            return true;

        const Vec3 start = EvaluateState(state);
        const Vec3 target = start + tangent;
        std::array<float, 3> targetBary{};
        if (!Barycentric3D(target, tri.local[0], tri.local[1], tri.local[2], targetBary)) {
            ++stats.clampedWalks;
            return false;
        }

        if (PointInBarycentric(targetBary, kInsideEpsilon)) {
            state.bary = targetBary;
            NormalizeBarycentric(state.bary);
            return true;
        }

        int crossEdge = -1;
        float crossT = std::numeric_limits<float>::infinity();
        for (int i = 0; i < 3; ++i) {
            if (targetBary[static_cast<size_t>(i)] >= -kInsideEpsilon)
                continue;
            const float denom =
                state.bary[static_cast<size_t>(i)] - targetBary[static_cast<size_t>(i)];
            if (std::fabs(denom) <= 1.0e-8f)
                continue;
            const float t = state.bary[static_cast<size_t>(i)] / denom;
            if (t >= -kInsideEpsilon && t < crossT) {
                crossT = std::clamp(t, 0.0f, 1.0f);
                crossEdge = i;
            }
        }

        if (crossEdge < 0) {
            state.bary = ClosestTriangleBarycentric3D(
                target, tri.local[0], tri.local[1], tri.local[2]);
            NormalizeBarycentric(state.bary);
            ++stats.clampedWalks;
            return false;
        }

        const Vec3 edgePoint = start + tangent * crossT;
        const int nextTriangle = tri.neighbors[crossEdge];
        if (nextTriangle < 0 || static_cast<size_t>(nextTriangle) >= surfaceTriangles_.size()) {
            state.bary = ClosestTriangleBarycentric3D(
                edgePoint, tri.local[0], tri.local[1], tri.local[2]);
            NormalizeBarycentric(state.bary);
            ++stats.clampedWalks;
            return false;
        }

        state.triangle = nextTriangle;
        const SurfaceTriangle& nextTri = surfaceTriangles_[static_cast<size_t>(nextTriangle)];
        if (!Barycentric3D(edgePoint, nextTri.local[0], nextTri.local[1], nextTri.local[2], state.bary)) {
            state.bary = ClosestTriangleBarycentric3D(
                edgePoint, nextTri.local[0], nextTri.local[1], nextTri.local[2]);
        }
        NormalizeBarycentric(state.bary);
        remaining = tangent * (1.0f - crossT);
        ++stats.walkSteps;
    }

    ++stats.clampedWalks;
    return false;
}

void SurfaceSlideSolver::ApplySurfaceCorrection(SolverParticle& particle,
                                                const Vec3& correction,
                                                SurfaceSlideWalkStats& stats) {
    if (particle.pinned)
        return;

    const float length = correction.Length();
    if (length <= 1.0e-8f)
        return;

    const int chunks = std::max(1, static_cast<int>(std::ceil(length / maxSurfaceStep_)));
    const Vec3 chunk = correction / static_cast<float>(chunks);
    for (int i = 0; i < chunks; ++i) {
        ++stats.walkCalls;
        if (!WalkSingleStep(particle.state, chunk, stats))
            break;
    }
    particle.currentPos = EvaluateState(particle.state);
}

void SurfaceSlideSolver::ResetSolverStates() {
    for (SolverParticle& particle : solverParticles_) {
        particle.state = particle.originalState;
        particle.currentPos = particle.originalPos;
    }
}

int SurfaceSlideSolver::ComputeSubsteps(const Vec3& localDelta) const {
    const float length = localDelta.Length();
    if (length <= 1.0e-7f)
        return 1;
    const float maxStep = std::max(
        averageRestEdgeLength_ *
            PositiveSolverSetting(settings_.maxSubstepRestScale,
                                  kDefaultSurfaceSlideSolverSettings.maxSubstepRestScale),
        1.0e-5f);
    return std::clamp(static_cast<int>(std::ceil(length / maxStep)), 1, MaxSubsteps());
}

Vec3 SurfaceSlideSolver::SeedTangentDelta(const Vec3& localDelta) const {
    if (seedSurfaceTriangle_ < 0 ||
        static_cast<size_t>(seedSurfaceTriangle_) >= surfaceTriangles_.size()) {
        return localDelta;
    }
    return ProjectOnPlane(
        localDelta, TriangleNormal(surfaceTriangles_[static_cast<size_t>(seedSurfaceTriangle_)]));
}

Vec3 SurfaceSlideSolver::FieldVectorForTriangle(int triangle,
                                                float seedCoeffU,
                                                float seedCoeffV) const {
    if (triangle < 0 ||
        static_cast<size_t>(triangle) >= transportedBasisU_.size() ||
        static_cast<size_t>(triangle) >= transportedBasisV_.size() ||
        static_cast<size_t>(triangle) >= transportVisited_.size() ||
        transportVisited_[static_cast<size_t>(triangle)] == 0u) {
        return {};
    }
    return transportedBasisU_[static_cast<size_t>(triangle)] * seedCoeffU +
           transportedBasisV_[static_cast<size_t>(triangle)] * seedCoeffV;
}

bool SurfaceSlideSolver::ParticleFanContainsTriangle(const SolverParticle& particle,
                                                     int triangle) const {
    if (triangle < 0)
        return false;
    const size_t offset = static_cast<size_t>(particle.fieldTriangleOffset);
    const size_t count = static_cast<size_t>(particle.fieldTriangleCount);
    if (offset + count > particleFieldTriangles_.size())
        return false;
    for (size_t i = 0; i < count; ++i) {
        if (particleFieldTriangles_[offset + i] == triangle)
            return true;
    }
    return false;
}

Vec3 SurfaceSlideSolver::ParticleFanFieldVector(const SolverParticle& particle,
                                                float seedCoeffU,
                                                float seedCoeffV) const {
    const float seedLength = std::sqrt(seedCoeffU * seedCoeffU + seedCoeffV * seedCoeffV);
    if (seedLength <= 1.0e-8f)
        return {};

    Vec3 normal = particle.fieldNormal;
    if (normal.LengthSq() <= 1.0e-12f)
        normal = StateNormal(particle.originalState);

    const size_t offset = static_cast<size_t>(particle.fieldTriangleOffset);
    const size_t count = static_cast<size_t>(particle.fieldTriangleCount);
    Vec3 accum{};
    float weightSum = 0.0f;
    if (offset + count <= particleFieldTriangles_.size() &&
        offset + count <= particleFieldTriangleWeights_.size()) {
        for (size_t i = 0; i < count; ++i) {
            const int triIndex = particleFieldTriangles_[offset + i];
            const Vec3 field = ProjectOnPlane(
                FieldVectorForTriangle(triIndex, seedCoeffU, seedCoeffV), normal);
            const float length = field.Length();
            if (length <= 1.0e-8f)
                continue;

            const float weight = std::max(0.0f, particleFieldTriangleWeights_[offset + i]);
            if (weight <= 1.0e-8f)
                continue;

            accum += (field / length) * weight;
            weightSum += weight;
        }
    }

    if (weightSum > 1.0e-8f && accum.LengthSq() > 1.0e-12f)
        return accum.Normalized() * seedLength;

    return FieldVectorForTriangle(particle.originalState.triangle, seedCoeffU, seedCoeffV);
}

Vec3 SurfaceSlideSolver::FieldVectorForParticleState(size_t solverParticleIndex,
                                                     int triangle,
                                                     float seedCoeffU,
                                                     float seedCoeffV) const {
    if (solverParticleIndex >= solverParticles_.size())
        return FieldVectorForTriangle(triangle, seedCoeffU, seedCoeffV);

    const SolverParticle& particle = solverParticles_[solverParticleIndex];
    if (ParticleFanContainsTriangle(particle, triangle) &&
        solverParticleIndex < goalFanFields_.size() &&
        goalFanFields_[solverParticleIndex].LengthSq() > 1.0e-12f &&
        triangle >= 0 &&
        static_cast<size_t>(triangle) < surfaceTriangles_.size()) {
        const Vec3 field = ProjectOnPlane(
            goalFanFields_[solverParticleIndex],
            TriangleNormal(surfaceTriangles_[static_cast<size_t>(triangle)]));
        if (field.LengthSq() > 1.0e-12f)
            return field;
    }

    return FieldVectorForTriangle(triangle, seedCoeffU, seedCoeffV);
}

bool SurfaceSlideSolver::WalkStateAlongParticleField(size_t solverParticleIndex,
                                                     SurfaceState& state,
                                                     float seedCoeffU,
                                                     float seedCoeffV,
                                                     float distanceScale,
                                                     SurfaceSlideWalkStats& stats) {
    const float totalDistance =
        std::sqrt(seedCoeffU * seedCoeffU + seedCoeffV * seedCoeffV) * distanceScale;
    if (totalDistance <= 1.0e-8f)
        return true;

    const int chunks = std::max(1, static_cast<int>(std::ceil(totalDistance / maxSurfaceStep_)));
    const float chunkDistance = totalDistance / static_cast<float>(chunks);
    for (int i = 0; i < chunks; ++i) {
        const Vec3 field = FieldVectorForParticleState(
            solverParticleIndex, state.triangle, seedCoeffU, seedCoeffV);
        const float fieldLength = field.Length();
        if (fieldLength <= 1.0e-8f)
            return false;

        ++stats.walkCalls;
        if (!WalkSingleStep(state, (field / fieldLength) * chunkDistance, stats))
            return false;
    }
    return true;
}

void SurfaceSlideSolver::BuildGoalTargets(float seedCoeffU,
                                          float seedCoeffV,
                                          SurfaceSlideWalkStats& stats) {
    if (goalPositions_.size() != solverParticles_.size())
        goalPositions_.resize(solverParticles_.size());
    if (goalActive_.size() != solverParticles_.size())
        goalActive_.resize(solverParticles_.size());
    if (goalFanFields_.size() != solverParticles_.size())
        goalFanFields_.resize(solverParticles_.size());
    std::fill(goalActive_.begin(), goalActive_.end(), 0u);
    std::fill(goalFanFields_.begin(), goalFanFields_.end(), Vec3{});

    for (size_t i = 0; i < solverParticles_.size(); ++i) {
        const SolverParticle& particle = solverParticles_[i];
        if (particle.grabWeight <= 1.0e-5f)
            continue;
        goalFanFields_[i] = ParticleFanFieldVector(particle, seedCoeffU, seedCoeffV);
        SurfaceState targetState = particle.originalState;
        (void)WalkStateAlongParticleField(
            i, targetState, seedCoeffU, seedCoeffV, particle.grabWeight, stats);
        goalPositions_[i] = EvaluateState(targetState);
        goalActive_[i] = 1u;
    }
}

void SurfaceSlideSolver::ApplyGoalConstraints(float seedCoeffU,
                                              float seedCoeffV,
                                              SurfaceSlideWalkStats& stats) {
    const float goalStiffness = SolverSetting(
        settings_.goalStiffness, kDefaultSurfaceSlideSolverSettings.goalStiffness);
    for (size_t i = 0; i < solverParticles_.size(); ++i) {
        SolverParticle& particle = solverParticles_[i];
        if (particle.grabWeight <= 1.0e-5f || i >= goalActive_.size() || goalActive_[i] == 0u)
            continue;

        const Vec3 field = FieldVectorForParticleState(
            i, particle.state.triangle, seedCoeffU, seedCoeffV);
        const float fieldLength = field.Length();
        if (fieldLength <= 1.0e-8f)
            continue;

        const Vec3 fieldDir = field / fieldLength;
        const float remaining = (goalPositions_[i] - particle.currentPos).Dot(fieldDir);
        if (remaining <= 1.0e-6f)
            continue;

        ApplySurfaceCorrection(
            particle, fieldDir * remaining * (goalStiffness * particle.grabWeight), stats);
    }
}

void SurfaceSlideSolver::ApplyEdgeConstraints(SurfaceSlideWalkStats& stats) {
    const float tensionStiff = SolverSetting(
        settings_.edgeTensionStiffness,
        kDefaultSurfaceSlideSolverSettings.edgeTensionStiffness);
    const float barrierRatio = SolverSetting(
        settings_.edgeCompressionBarrierRatio,
        kDefaultSurfaceSlideSolverSettings.edgeCompressionBarrierRatio);
    const float barrierStiff = SolverSetting(
        settings_.edgeCompressionBarrierStiffness,
        kDefaultSurfaceSlideSolverSettings.edgeCompressionBarrierStiffness);

    for (const SolverEdge& edge : solverEdges_) {
        SolverParticle& a = solverParticles_[static_cast<size_t>(edge.a)];
        SolverParticle& b = solverParticles_[static_cast<size_t>(edge.b)];
        const Vec3 delta = b.currentPos - a.currentPos;
        const float len = delta.Length();
        if (len <= 1.0e-8f)
            continue;

        const float error = len - edge.restLength;
        float stiffness = tensionStiff;
        float solveError = error;
        if (error < 0.0f) {
            const float minLength = edge.restLength * barrierRatio;
            if (len >= minLength)
                continue;
            solveError = len - minLength;
            stiffness = barrierStiff;
        }
        if (std::fabs(solveError) <= 1.0e-6f)
            continue;

        const Vec3 direction = delta / len;
        const Vec3 correction = direction * (solveError * stiffness);
        if (a.pinned && b.pinned)
            continue;
        if (a.pinned) {
            ApplySurfaceCorrection(b, -correction, stats);
        } else if (b.pinned) {
            ApplySurfaceCorrection(a, correction, stats);
        } else {
            ApplySurfaceCorrection(a, correction * 0.5f, stats);
            ApplySurfaceCorrection(b, -correction * 0.5f, stats);
        }
    }
}

void SurfaceSlideSolver::UpdateCompressionWeights() {
    currentIncidentLengthSums_.assign(solverParticles_.size(), 0.0f);
    compressionWeights_.assign(solverParticles_.size(), 0.0f);

    for (const SolverEdge& edge : solverEdges_) {
        const SolverParticle& a = solverParticles_[static_cast<size_t>(edge.a)];
        const SolverParticle& b = solverParticles_[static_cast<size_t>(edge.b)];
        const float len = Distance(a.currentPos, b.currentPos);
        currentIncidentLengthSums_[static_cast<size_t>(edge.a)] += len;
        currentIncidentLengthSums_[static_cast<size_t>(edge.b)] += len;
    }

    for (size_t i = 0; i < solverParticles_.size(); ++i) {
        const float restSum = solverParticles_[i].restIncidentLengthSum;
        if (restSum <= 1.0e-8f)
            continue;
        const float rawCompression = 1.0f - currentIncidentLengthSums_[i] / restSum;
        compressionWeights_[i] = CompressionRamp(std::max(0.0f, rawCompression));
    }
}

void SurfaceSlideSolver::ApplyCompressionLaplacian(SurfaceSlideWalkStats& stats) {
    laplacianSums_.assign(solverParticles_.size(), Vec3{});
    laplacianCounts_.assign(solverParticles_.size(), 0);

    for (const SolverEdge& edge : solverEdges_) {
        const Vec3 a = solverParticles_[static_cast<size_t>(edge.a)].currentPos;
        const Vec3 b = solverParticles_[static_cast<size_t>(edge.b)].currentPos;
        laplacianSums_[static_cast<size_t>(edge.a)] += b;
        laplacianSums_[static_cast<size_t>(edge.b)] += a;
        ++laplacianCounts_[static_cast<size_t>(edge.a)];
        ++laplacianCounts_[static_cast<size_t>(edge.b)];
    }

    const float lapStiffness = SolverSetting(
        settings_.compressionLaplacianStiffness,
        kDefaultSurfaceSlideSolverSettings.compressionLaplacianStiffness);

    for (size_t i = 0; i < solverParticles_.size(); ++i) {
        const float compression = compressionWeights_[i];
        if (compression <= 1.0e-5f || laplacianCounts_[i] <= 0 || solverParticles_[i].pinned)
            continue;

        SolverParticle& particle = solverParticles_[i];
        const Vec3 neighborAverage = laplacianSums_[i] / static_cast<float>(laplacianCounts_[i]);
        const float weight = lapStiffness * compression;
        ApplySurfaceCorrection(particle, (neighborAverage - particle.currentPos) * weight, stats);
    }
}

void SurfaceSlideSolver::ApplyMotionLaplacian(SurfaceSlideWalkStats& stats) {
    const float stiffness = SolverSetting(
        settings_.motionLaplacianStiffness,
        kDefaultSurfaceSlideSolverSettings.motionLaplacianStiffness);
    if (std::fabs(stiffness) <= 1.0e-6f)
        return;

    laplacianSums_.assign(solverParticles_.size(), Vec3{});
    laplacianCounts_.assign(solverParticles_.size(), 0);

    for (const SolverEdge& edge : solverEdges_) {
        const SolverParticle& a = solverParticles_[static_cast<size_t>(edge.a)];
        const SolverParticle& b = solverParticles_[static_cast<size_t>(edge.b)];
        const Vec3 aMotion = a.currentPos - a.originalPos;
        const Vec3 bMotion = b.currentPos - b.originalPos;
        laplacianSums_[static_cast<size_t>(edge.a)] += bMotion;
        laplacianSums_[static_cast<size_t>(edge.b)] += aMotion;
        ++laplacianCounts_[static_cast<size_t>(edge.a)];
        ++laplacianCounts_[static_cast<size_t>(edge.b)];
    }

    for (size_t i = 0; i < solverParticles_.size(); ++i) {
        if (laplacianCounts_[i] <= 0 || solverParticles_[i].pinned)
            continue;

        SolverParticle& particle = solverParticles_[i];
        const Vec3 currentMotion = particle.currentPos - particle.originalPos;
        const Vec3 neighborMotionAverage =
            laplacianSums_[i] / static_cast<float>(laplacianCounts_[i]);
        ApplySurfaceCorrection(
            particle, (neighborMotionAverage - currentMotion) * stiffness, stats);
    }
}

void SurfaceSlideSolver::ApplyAngleEdgeConstraint(int aIndex,
                                                  int bIndex,
                                                  float targetLength,
                                                  float weight,
                                                  SurfaceSlideWalkStats& stats) {
    if (targetLength <= 1.0e-8f || weight <= 1.0e-5f)
        return;

    SolverParticle& a = solverParticles_[static_cast<size_t>(aIndex)];
    SolverParticle& b = solverParticles_[static_cast<size_t>(bIndex)];
    const Vec3 delta = b.currentPos - a.currentPos;
    const float len = delta.Length();
    if (len <= 1.0e-8f)
        return;

    const float error = len - targetLength;
    if (std::fabs(error) <= 1.0e-6f || (a.pinned && b.pinned))
        return;

    const Vec3 direction = delta / len;
    const Vec3 correction = direction * (error * weight);
    if (a.pinned) {
        ApplySurfaceCorrection(b, -correction, stats);
    } else if (b.pinned) {
        ApplySurfaceCorrection(a, correction, stats);
    } else {
        ApplySurfaceCorrection(a, correction * 0.5f, stats);
        ApplySurfaceCorrection(b, -correction * 0.5f, stats);
    }
}

void SurfaceSlideSolver::ApplyAngleConstraints(SurfaceSlideWalkStats& stats) {
    const float angleStiff = SolverSetting(
        settings_.angleStiffness, kDefaultSurfaceSlideSolverSettings.angleStiffness);

    for (const SolverTriangle& tri : solverTriangles_) {
        const SolverParticle& v0 = solverParticles_[static_cast<size_t>(tri.v[0])];
        const SolverParticle& v1 = solverParticles_[static_cast<size_t>(tri.v[1])];
        const SolverParticle& v2 = solverParticles_[static_cast<size_t>(tri.v[2])];

        const float l01 = Distance(v0.currentPos, v1.currentPos);
        const float l12 = Distance(v1.currentPos, v2.currentPos);
        const float l20 = Distance(v2.currentPos, v0.currentPos);
        const float currentPerimeter = l01 + l12 + l20;
        if (currentPerimeter <= 1.0e-8f || tri.restPerimeter <= 1.0e-8f)
            continue;

        const float perimeterCompression =
            CompressionRamp(std::max(0.0f, 1.0f - currentPerimeter / tri.restPerimeter));
        const float vertexCompression = std::max(
            compressionWeights_[static_cast<size_t>(tri.v[0])],
            std::max(compressionWeights_[static_cast<size_t>(tri.v[1])],
                     compressionWeights_[static_cast<size_t>(tri.v[2])]));
        const float compression = std::max(perimeterCompression, vertexCompression);
        if (compression <= 1.0e-5f)
            continue;

        const float scale = currentPerimeter / tri.restPerimeter;
        const float weight = angleStiff * compression;
        ApplyAngleEdgeConstraint(tri.v[0], tri.v[1], tri.restEdgeLength[0] * scale, weight, stats);
        ApplyAngleEdgeConstraint(tri.v[1], tri.v[2], tri.restEdgeLength[1] * scale, weight, stats);
        ApplyAngleEdgeConstraint(tri.v[2], tri.v[0], tri.restEdgeLength[2] * scale, weight, stats);
    }
}

void SurfaceSlideSolver::Solve(const Vec3& localDelta, SurfaceSlideWalkStats& stats) {
    ResetSolverStates();

    const Vec3 seedDelta = SeedTangentDelta(localDelta);
    const int substeps = ComputeSubsteps(seedDelta);
    const int iterations = IterationsPerSubstep();
    stats.substeps = static_cast<double>(substeps);
    stats.iterations = static_cast<double>(substeps * iterations);

    if (seedDelta.LengthSq() <= 1.0e-14f)
        return;

    for (int substep = 1; substep <= substeps; ++substep) {
        const float t = static_cast<float>(substep) / static_cast<float>(substeps);
        const Vec3 stepDelta = seedDelta * t;
        float seedCoeffU = 0.0f;
        float seedCoeffV = 0.0f;
        if (seedSurfaceTriangle_ >= 0 &&
            static_cast<size_t>(seedSurfaceTriangle_) < transportedBasisU_.size() &&
            static_cast<size_t>(seedSurfaceTriangle_) < transportedBasisV_.size()) {
            seedCoeffU = stepDelta.Dot(transportedBasisU_[static_cast<size_t>(seedSurfaceTriangle_)]);
            seedCoeffV = stepDelta.Dot(transportedBasisV_[static_cast<size_t>(seedSurfaceTriangle_)]);
        }
        BuildGoalTargets(seedCoeffU, seedCoeffV, stats);

        for (int iteration = 0; iteration < iterations; ++iteration) {
            ApplyGoalConstraints(seedCoeffU, seedCoeffV, stats);
            ApplyEdgeConstraints(stats);
            UpdateCompressionWeights();
            ApplyCompressionLaplacian(stats);
            UpdateCompressionWeights();
            ApplyAngleConstraints(stats);
            ApplyMotionLaplacian(stats);
        }
    }
}

} // namespace clay::sculpting
