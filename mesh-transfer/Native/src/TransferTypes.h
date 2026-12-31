#pragma once

#include "TransferMath.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::transfer {

struct VertexId {
    uint32_t value = 0u;
    constexpr bool operator==(const VertexId&) const noexcept = default;
    constexpr auto operator<=>(const VertexId&) const noexcept = default;
};

struct FaceId {
    uint32_t value = 0u;
    constexpr bool operator==(const FaceId&) const noexcept = default;
    constexpr auto operator<=>(const FaceId&) const noexcept = default;
};

struct RevisionToken {
    uint64_t value = 0u;
    constexpr bool operator==(const RevisionToken&) const noexcept = default;
};

struct FlatIndexLists {
    std::vector<int> counts;
    std::vector<int> offsets;
    std::vector<int> indices;

    bool operator==(const FlatIndexLists&) const noexcept = default;

    size_t size() const noexcept { return counts.size(); }
    bool empty() const noexcept { return counts.empty(); }
    size_t TotalIndexCount() const noexcept { return indices.size(); }

    std::span<const int> operator[](size_t face) const noexcept {
        if (face >= counts.size() || face >= offsets.size()) return {};
        const int off = offsets[face];
        const int cnt = counts[face];
        if (off < 0 || cnt <= 0 || static_cast<size_t>(off + cnt) > indices.size())
            return {};
        return std::span<const int>(indices.data() + off, static_cast<size_t>(cnt));
    }

    int Value(size_t face, size_t corner) const noexcept {
        const auto s = (*this)[face];
        return corner < s.size() ? s[corner] : -1;
    }

    void PushFace(std::span<const int> verts) {
        offsets.push_back(static_cast<int>(indices.size()));
        counts.push_back(static_cast<int>(verts.size()));
        indices.insert(indices.end(), verts.begin(), verts.end());
    }

    void RebuildOffsets() {
        offsets.resize(counts.size());
        int cursor = 0;
        for (size_t i = 0; i < counts.size(); ++i) {
            offsets[i] = cursor;
            cursor += std::max(0, counts[i]);
        }
    }

    std::vector<std::vector<int>> ToNested() const {
        std::vector<std::vector<int>> out;
        out.reserve(counts.size());
        for (size_t f = 0; f < counts.size(); ++f) {
            const auto s = (*this)[f];
            out.emplace_back(s.begin(), s.end());
        }
        return out;
    }
};

struct CornerFloatSet {
    std::string name;
    uint32_t componentCount = 0u;
    std::string usdTypeName;
    std::vector<float> values;
    FlatIndexLists loops;

    size_t ValueCount() const noexcept {
        return componentCount > 0u ? values.size() / componentCount : 0u;
    }

    bool IsValid(size_t faceCount) const noexcept {
        if (componentCount == 0u || (values.size() % componentCount) != 0u)
            return false;
        if (loops.size() != faceCount || loops.offsets.size() != faceCount)
            return false;
        const size_t valCount = ValueCount();
        for (int idx : loops.indices) {
            if (idx >= 0 && static_cast<size_t>(idx) >= valCount)
                return false;
        }
        return true;
    }
};

std::string ExtractUVSetPrimvarName(std::string_view cornerSetName);

enum class PrimvarDomain {
    Constant = 0,
    Vertex = 1,
    Uniform = 2,
    FaceVarying = 3,
    Varying = 4
};

enum class PrimvarValueType {
    Float = 0,
    Int = 1
};

enum class PrimvarRole {
    Generic = 0,
    Color = 1,
    TexCoord = 2,
    Normal = 3,
    SkinJointIndices = 4,
    SkinJointWeights = 5
};

enum class PrimvarTransferPolicy {
    Interpolate = 0,
    Copy = 1,
    SkinWeights = 2
};

struct PrimvarDescriptor {
    std::string name;
    PrimvarDomain domain = PrimvarDomain::Vertex;
    PrimvarValueType valueType = PrimvarValueType::Float;
    uint32_t componentCount = 1u;
    uint32_t elementSize = 1u;
    PrimvarRole role = PrimvarRole::Generic;
    PrimvarTransferPolicy transferPolicy = PrimvarTransferPolicy::Interpolate;

    size_t ValueWidth() const noexcept {
        return static_cast<size_t>(componentCount) * static_cast<size_t>(elementSize);
    }

    bool IsValid() const noexcept {
        return !name.empty() && componentCount >= 1u && componentCount <= 16u &&
               elementSize >= 1u && elementSize <= 64u;
    }
};

struct IndexedPrimvar {
    PrimvarDescriptor descriptor;
    std::vector<uint8_t> assigned;
    std::vector<float> floatValues;
    std::vector<int> intValues;

    size_t ValueWidth() const noexcept { return descriptor.ValueWidth(); }

    bool IsValid(size_t slotCount) const noexcept {
        if (!descriptor.IsValid()) return false;
        if (assigned.size() != slotCount) return false;
        const size_t expected = slotCount * ValueWidth();
        if (descriptor.valueType == PrimvarValueType::Float)
            return floatValues.size() == expected;
        return intValues.size() == expected;
    }
};

struct IndexedMeshData {
    std::vector<float> vertices; // flat xyz
    FlatIndexLists faces;
    std::vector<VertexId> denseVertexIds;
    std::vector<FaceId> denseFaceIds;
    std::vector<std::string> faceMaterialIds;
    std::vector<CornerFloatSet> cornerFloatSets;
    std::vector<IndexedPrimvar> primvars;

    size_t VertexCount() const noexcept { return vertices.size() / 3u; }
    size_t FaceCount() const noexcept { return faces.size(); }

    IndexedMeshData Copy() const { return *this; }
};

enum class TransferSolveSpace {
    Local = 0,
    World = 1
};

struct TransferMeshSnapshot {
    std::string meshId;
    uint64_t instanceSerial = 0u;
    RevisionToken topologyRevision{};
    RevisionToken positionRevision{};
    RevisionToken attributeRevision{};
    RevisionToken transformRevision{};
    Mat4 worldTransform = Mat4::Identity();
    std::string materialId;
    std::shared_ptr<const IndexedMeshData> mesh;

    bool IsValid() const noexcept {
        return !meshId.empty() && mesh != nullptr &&
               !mesh->vertices.empty() && !mesh->faces.empty();
    }

    size_t VertexCount() const noexcept { return mesh ? mesh->VertexCount() : 0u; }
    size_t FaceCount() const noexcept { return mesh ? mesh->FaceCount() : 0u; }

    std::string_view FaceMaterial(size_t faceIndex) const noexcept {
        if (mesh && faceIndex < mesh->faceMaterialIds.size() &&
            !mesh->faceMaterialIds[faceIndex].empty()) {
            return mesh->faceMaterialIds[faceIndex];
        }
        return materialId;
    }
};

Mat4 MeshLocalToSolve(const TransferMeshSnapshot& snapshot, TransferSolveSpace space) noexcept;
Mat4 SolveToMeshLocal(const TransferMeshSnapshot& snapshot, TransferSolveSpace space) noexcept;
Mat4 TargetSolveToWorld(const TransferMeshSnapshot& target, TransferSolveSpace space) noexcept;

uint64_t HashRevisionValue(uint64_t seed, uint64_t value) noexcept;
uint64_t HashRevisionString(uint64_t seed, std::string_view value) noexcept;

struct TransferRevisionFingerprint {
    std::string sourceMeshId;
    std::string targetMeshId;
    uint64_t sourceInstanceSerial = 0u;
    uint64_t targetInstanceSerial = 0u;
    RevisionToken sourceTopologyRevision{};
    RevisionToken sourcePositionRevision{};
    RevisionToken sourceTransformRevision{};
    RevisionToken targetTopologyRevision{};
    RevisionToken targetPositionRevision{};
    RevisionToken targetTransformRevision{};

    bool IsValid() const noexcept {
        return !sourceMeshId.empty() && !targetMeshId.empty() &&
               sourceMeshId != targetMeshId;
    }

    uint64_t Hash() const noexcept;
    bool operator==(const TransferRevisionFingerprint&) const noexcept = default;
};

struct TransferSurfaceLocator {
    std::string meshId;
    FaceId faceId{};
    std::array<int, 3> triangleDenseVertices{-1, -1, -1};
    Vec3 barycentric{1.0f, 0.0f, 0.0f};
    Vec3 localPosition{};
    Vec3 localNormal{0.0f, 1.0f, 0.0f};
    RevisionToken topologyRevision{};
    RevisionToken positionRevision{};

    bool IsValid() const noexcept {
        return !meshId.empty() &&
               triangleDenseVertices[0] >= 0 &&
               triangleDenseVertices[1] >= 0 &&
               triangleDenseVertices[2] >= 0 &&
               IsFinite(barycentric) &&
               IsFinite(localPosition) &&
               IsFinite(localNormal);
    }
};

struct TransferLandmarkPair {
    uint64_t id = 0u;
    TransferSurfaceLocator source;
    TransferSurfaceLocator target;
    float weight = 1.0f;
};

struct TransferSolverOptions {
    TransferSolveSpace solveSpace = TransferSolveSpace::Local;
    bool allowUniformScale = false;
    size_t maximumGraphNodes = 128u;
    size_t graphNeighborCount = 4u;
    size_t vertexInfluenceCount = 4u;
    int nonRigidIterations = 18;
    int icpLevels = 3;
    float landmarkWeight = 12.0f;
    float rigidityWeight = 2.0f;
    float surfaceWeight = 0.35f;
    float maximumDistanceFraction = 0.12f;
    float minimumNormalAgreement = -0.15f;
    float maximumStretch = 3.0f;

    bool operator==(const TransferSolverOptions&) const noexcept = default;
};

enum class TransferQualityClass {
    Good = 0,
    Review = 1,
    Poor = 2
};

struct TransferWorkloadStats {
    size_t sourceVertices = 0u;
    size_t targetVertices = 0u;
    size_t sourceTriangles = 0u;
    size_t targetTriangles = 0u;
    size_t landmarkPairs = 0u;
    size_t graphNodes = 0u;
    size_t graphEdges = 0u;
    size_t iterations = 0u;
    size_t acceptedDenseMatches = 0u;
    size_t rejectedDenseMatches = 0u;
    size_t cancellationChecks = 0u;
};

struct TransferQualityDiagnostics {
    TransferQualityClass classification = TransferQualityClass::Poor;
    bool underconstrained = false;
    float landmarkRms = 0.0f;
    float landmarkMaximum = 0.0f;
    std::vector<float> landmarkResiduals;
    float targetCoverage = 0.0f;
    float distanceMedian = 0.0f;
    float distanceP95 = 0.0f;
    float maximumLocalStretch = 1.0f;
    size_t invertedTriangleCount = 0u;
    std::vector<std::string> reasons;
    TransferWorkloadStats workload;
};

struct TransferDiagnosticPoint {
    Vec3 solvePosition{};
    float normalizedError = 0.0f;
    bool accepted = false;
};

struct EmbeddedDeformationNode {
    size_t denseVertex = 0u;
    Vec3 restSolvePosition{};
    Quat rotation = Quat::Identity();
    Vec3 translation{};
    std::vector<uint32_t> neighbors;
};

struct EmbeddedDeformationGraph {
    std::vector<EmbeddedDeformationNode> nodes;
    std::vector<std::array<uint32_t, 4>> vertexNodes;
    std::vector<std::array<float, 4>> vertexWeights;
};

enum class TransferSampleRejection {
    None = 0,
    EmptySource = 1,
    OutsideDistanceLimit = 2,
    NormalMismatch = 3
};

struct TransferSurfaceSample {
    bool accepted = false;
    std::string sourceMeshId;
    int sourceDenseFace = -1;
    int sourceDenseTriangle = -1;
    FaceId sourceFaceId{};
    std::string sourceMaterialId;
    std::array<int, 3> sourceTriangleDenseVertices{-1, -1, -1};
    Vec3 barycentric{1.0f, 0.0f, 0.0f};
    Vec3 sourcePoint{};
    Vec3 sourceNormal{0.0f, 1.0f, 0.0f};
    float distance = 0.0f;
    float normalAgreement = 1.0f;
    float confidence = 0.0f;
    TransferSampleRejection rejection = TransferSampleRejection::None;
};

using TransferCancellation = std::function<bool()>;
using TransferProgress = std::function<void(float, const char*)>;

class TransferCorrespondenceMap;

struct TransferSolveRequest {
    TransferMeshSnapshot source;
    TransferMeshSnapshot target;
    std::vector<TransferLandmarkPair> landmarks;
    TransferSolverOptions options;
    TransferCancellation isCancelled;
    TransferProgress reportProgress;
};

struct TransferSolveResult {
    std::shared_ptr<const TransferCorrespondenceMap> map;
    TransferQualityDiagnostics diagnostics;
    bool cancelled = false;
    std::string error;

    bool Succeeded() const noexcept {
        return map != nullptr && !cancelled && error.empty();
    }
};

std::optional<Vec3> EvaluateSurfaceLocatorLocalPosition(
    const TransferMeshSnapshot& snapshot,
    const TransferSurfaceLocator& locator);

std::optional<TransferSurfaceLocator> RebindSurfaceLocator(
    const TransferMeshSnapshot& snapshot,
    const TransferSurfaceLocator& locator);

bool LandmarkPairMatchesSnapshots(const TransferLandmarkPair& pair,
                                  const TransferMeshSnapshot& source,
                                  const TransferMeshSnapshot& target);

std::optional<TransferLandmarkPair> RebindLandmarkPair(
    const TransferLandmarkPair& pair,
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target);

} // namespace clay::transfer
