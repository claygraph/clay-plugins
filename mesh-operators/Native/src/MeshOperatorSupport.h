#pragma once

#include <clay_ext/clay_ext.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_operators {

inline clay::ext::Mat4 MakeReflectionMat4(int32_t axis) noexcept {
    clay::ext::Mat4 reflection = clay::ext::Mat4::Identity();
    if (axis >= 0 && axis <= 2)
        reflection.m[axis * 5] = -1.0f;
    return reflection;
}

inline float AxisCoordinate(const clay::ext::Vec3& p, int32_t axis) noexcept {
    switch (axis) {
        case 1: return p.y;
        case 2: return p.z;
        case 0:
        default: return p.x;
    }
}

inline clay::ext::Vec3 PositionAt(const std::vector<clay::ext::Vec3>& positions,
                                  uint32_t index) noexcept {
    if (index >= positions.size())
        return clay::ext::Vec3::Zero();
    return positions[index];
}

inline ClayMeshKernelTopologyInput MakeTopologyInput(
    const clay::ext::MeshOpBuffer& buffer,
    std::vector<ClayVec3>& rawPositionsOut,
    const ClayMeshUvSetView* activeUvSet = nullptr) {
    rawPositionsOut.clear();
    rawPositionsOut.reserve(buffer.positions.size());
    for (const clay::ext::Vec3& p : buffer.positions)
        rawPositionsOut.push_back(p);

    ClayMeshKernelTopologyInput input{};
    input.struct_size = sizeof(ClayMeshKernelTopologyInput);
    input.positions = rawPositionsOut.empty() ? nullptr : rawPositionsOut.data();
    input.vertex_count = static_cast<uint64_t>(rawPositionsOut.size());
    input.face_vertex_counts =
        buffer.faceVertexCounts.empty() ? nullptr : buffer.faceVertexCounts.data();
    input.face_count = static_cast<uint64_t>(buffer.faceVertexCounts.size());
    input.face_vertex_indices =
        buffer.faceVertexIndices.empty() ? nullptr : buffer.faceVertexIndices.data();
    input.index_count = static_cast<uint64_t>(buffer.faceVertexIndices.size());
    input.active_uv_set = activeUvSet;
    return input;
}

inline void BuildCorrespondenceFromTopologyOutput(clay::ext::MeshTopologyOutput& result,
                                                  clay::ext::MeshOpCorrespondenceMesh& out) {
    const size_t vertexCount = result.positions.size();
    const size_t faceCount = result.faceVertexCounts.size();
    const size_t indexCount = result.faceVertexIndices.size();

    out.positions = std::move(result.positions);
    out.faceVertexCounts = std::move(result.faceVertexCounts);
    out.faceVertexIndices = std::move(result.faceVertexIndices);
    out.resetAttributes = false;
    out.updateNormals = true;
    out.recalculateSmoothNormals = false;
    out.smoothNormalAngleDegrees = 180.0f;

    out.vertexSourceOffsets.clear();
    out.vertexSources.clear();
    if (result.vertexSourceOffsets.size() == vertexCount + 1u) {
        const size_t totalSources = static_cast<size_t>(result.vertexSourceOffsets.back());
        if (result.vertexSourceIndices.size() == totalSources &&
            result.vertexSourceWeights.size() == totalSources) {
            out.vertexSourceOffsets = std::move(result.vertexSourceOffsets);
            out.vertexSources.resize(totalSources);
            for (size_t k = 0; k < totalSources; ++k) {
                out.vertexSources[k] = ClayMeshOpWeightedSource{
                    result.vertexSourceIndices[k],
                    result.vertexSourceWeights[k],
                };
            }
        }
    }

    out.faceSources.clear();
    if (result.faceSources.size() == faceCount)
        out.faceSources = std::move(result.faceSources);

    out.cornerSources.clear();
    if (result.cornerSources.size() == indexCount)
        out.cornerSources = std::move(result.cornerSources);

    out.faceTransforms.clear();
    out.vertexTransforms.clear();
}

inline float TriangleAreaSquared(const std::vector<clay::ext::Vec3>& positions,
                                 uint32_t ia,
                                 uint32_t ib,
                                 uint32_t ic) noexcept {
    if (ia >= positions.size() || ib >= positions.size() || ic >= positions.size())
        return 0.0f;
    const clay::ext::Vec3 e1 = positions[ib] - positions[ia];
    const clay::ext::Vec3 e2 = positions[ic] - positions[ia];
    return clay::ext::Cross(e1, e2).LengthSq();
}

inline bool ExtractWeldedRawMesh(const clay::ext::MeshOpBuffer& input,
                                 clay::ext::MeshOpBuffer& out,
                                 std::string& error) {
    out.Clear();

    const size_t vertexCount = input.positions.size();
    if (vertexCount == 0u || input.faceVertexCounts.empty()) {
        error = "Input mesh has no valid faces.";
        return false;
    }

    std::vector<int32_t> oldToNew(vertexCount, -1);

    constexpr float kWeldEpsilon = 1.0e-6f;
    struct Vec3Key {
        int64_t x = 0;
        int64_t y = 0;
        int64_t z = 0;

        bool operator<(const Vec3Key& other) const noexcept {
            if (x != other.x) return x < other.x;
            if (y != other.y) return y < other.y;
            return z < other.z;
        }
    };

    auto quantize = [](float value) noexcept -> int64_t {
        if (!std::isfinite(value))
            return 0;
        return static_cast<int64_t>(std::round(value / kWeldEpsilon));
    };

    auto makeKey = [&](const clay::ext::Vec3& p) noexcept {
        return Vec3Key{quantize(p.x), quantize(p.y), quantize(p.z)};
    };

    std::map<Vec3Key, uint32_t> weldMap;
    out.faceVertexCounts.reserve(input.faceVertexCounts.size());
    out.faceVertexIndices.reserve(input.faceVertexIndices.size());

    size_t cursor = 0u;
    for (uint32_t count : input.faceVertexCounts) {
        if (cursor + count > input.faceVertexIndices.size())
            break;
        if (count < 3u) {
            cursor += count;
            continue;
        }

        std::vector<uint32_t> remappedFace;
        remappedFace.reserve(count);
        for (uint32_t k = 0u; k < count; ++k) {
            const uint32_t sourceVertex = input.faceVertexIndices[cursor + k];
            if (sourceVertex >= vertexCount)
                continue;

            int32_t& newIndex = oldToNew[sourceVertex];
            if (newIndex == -1) {
                const clay::ext::Vec3& position = input.positions[sourceVertex];
                const Vec3Key key = makeKey(position);
                const auto it = weldMap.find(key);
                if (it != weldMap.end()) {
                    newIndex = static_cast<int32_t>(it->second);
                } else {
                    const uint32_t created = static_cast<uint32_t>(out.positions.size());
                    newIndex = static_cast<int32_t>(created);
                    weldMap.emplace(key, created);
                    out.positions.push_back(position);
                }
            }
            remappedFace.push_back(static_cast<uint32_t>(newIndex));
        }
        cursor += count;

        if (remappedFace.empty())
            continue;

        std::vector<uint32_t> cleanFace;
        cleanFace.reserve(remappedFace.size());
        for (size_t i = 0u; i < remappedFace.size(); ++i) {
            if (remappedFace[i] != remappedFace[(i + 1u) % remappedFace.size()])
                cleanFace.push_back(remappedFace[i]);
        }

        std::unordered_set<uint32_t> seen;
        std::vector<uint32_t> uniqueFace;
        uniqueFace.reserve(cleanFace.size());
        for (uint32_t index : cleanFace) {
            if (seen.insert(index).second)
                uniqueFace.push_back(index);
        }
        if (uniqueFace.size() < 3u)
            continue;

        bool hasValidTri = false;
        for (size_t j = 1u; j + 1u < uniqueFace.size(); ++j) {
            const uint32_t a = uniqueFace[0];
            const uint32_t b = uniqueFace[j];
            const uint32_t c = uniqueFace[j + 1u];
            if (a == b || b == c || c == a)
                continue;
            if (TriangleAreaSquared(out.positions, a, b, c) >= 1.0e-20f) {
                hasValidTri = true;
                break;
            }
        }
        if (!hasValidTri)
            continue;

        out.faceVertexCounts.push_back(static_cast<uint32_t>(uniqueFace.size()));
        out.faceVertexIndices.insert(
            out.faceVertexIndices.end(), uniqueFace.begin(), uniqueFace.end());
    }

    if (out.faceVertexCounts.empty()) {
        error = "Input mesh has no non-degenerate faces.";
        return false;
    }
    return true;
}

} // namespace clay::mesh_operators
