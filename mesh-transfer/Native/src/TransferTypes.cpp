#include "TransferTypes.h"

#include <algorithm>
#include <cmath>

namespace clay::transfer {

std::string ExtractUVSetPrimvarName(std::string_view cornerSetName) {
    // Format: "uv:<slot>:<primvarName>" or "uv:<slot>:primvars:<name>|<display>"
    std::string_view tail = cornerSetName;
    if (tail.starts_with("uv:")) {
        tail.remove_prefix(3u);
        const size_t colon = tail.find(':');
        if (colon != std::string_view::npos)
            tail.remove_prefix(colon + 1u);
        else
            return "st";
    }
    const size_t pipe = tail.find('|');
    if (pipe != std::string_view::npos)
        tail = tail.substr(0u, pipe);
    if (tail.starts_with("primvars:"))
        tail.remove_prefix(9u);
    return tail.empty() ? std::string("st") : std::string(tail);
}

Mat4 MeshLocalToSolve(const TransferMeshSnapshot& snapshot, TransferSolveSpace space) noexcept {
    return space == TransferSolveSpace::World ? snapshot.worldTransform : Mat4::Identity();
}

Mat4 SolveToMeshLocal(const TransferMeshSnapshot& snapshot, TransferSolveSpace space) noexcept {
    return space == TransferSolveSpace::World ? snapshot.worldTransform.Inverse() : Mat4::Identity();
}

Mat4 TargetSolveToWorld(const TransferMeshSnapshot& target, TransferSolveSpace space) noexcept {
    return space == TransferSolveSpace::World ? Mat4::Identity() : target.worldTransform;
}

uint64_t HashRevisionValue(uint64_t seed, uint64_t value) noexcept {
    // FNV-1a mix with splitmix64 avalanche
    uint64_t x = seed ^ (value + 0x9e3779b97f4a7c15ULL);
    x = (x ^ (x >> 30u)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27u)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31u);
}

uint64_t HashRevisionString(uint64_t seed, std::string_view value) noexcept {
    uint64_t h = seed;
    for (unsigned char c : value) {
        h ^= static_cast<uint64_t>(c);
        h *= 1099511628211ULL;
    }
    return HashRevisionValue(h, value.size());
}

uint64_t TransferRevisionFingerprint::Hash() const noexcept {
    uint64_t h = 14695981039346656037ULL;
    h = HashRevisionString(h, sourceMeshId);
    h = HashRevisionString(h, targetMeshId);
    h = HashRevisionValue(h, sourceInstanceSerial);
    h = HashRevisionValue(h, targetInstanceSerial);
    h = HashRevisionValue(h, sourceTopologyRevision.value);
    h = HashRevisionValue(h, sourcePositionRevision.value);
    h = HashRevisionValue(h, sourceTransformRevision.value);
    h = HashRevisionValue(h, targetTopologyRevision.value);
    h = HashRevisionValue(h, targetPositionRevision.value);
    h = HashRevisionValue(h, targetTransformRevision.value);
    return h;
}

std::optional<Vec3> EvaluateSurfaceLocatorLocalPosition(
    const TransferMeshSnapshot& snapshot,
    const TransferSurfaceLocator& locator) {
    if (!snapshot.IsValid() || !locator.IsValid())
        return std::nullopt;
    const size_t vertCount = snapshot.VertexCount();
    const auto& verts = snapshot.mesh->vertices;
    for (int idx : locator.triangleDenseVertices) {
        if (idx < 0 || static_cast<size_t>(idx) >= vertCount)
            return std::nullopt;
    }
    const auto pos = [&](int idx) -> Vec3 {
        const size_t o = static_cast<size_t>(idx) * 3u;
        return {verts[o], verts[o + 1u], verts[o + 2u]};
    };
    const Vec3 a = pos(locator.triangleDenseVertices[0]);
    const Vec3 b = pos(locator.triangleDenseVertices[1]);
    const Vec3 c = pos(locator.triangleDenseVertices[2]);
    return a * locator.barycentric.x + b * locator.barycentric.y + c * locator.barycentric.z;
}

std::optional<TransferSurfaceLocator> RebindSurfaceLocator(
    const TransferMeshSnapshot& snapshot,
    const TransferSurfaceLocator& locator) {
    if (!snapshot.IsValid() || !locator.IsValid() || locator.meshId != snapshot.meshId)
        return std::nullopt;
    const auto& mesh = *snapshot.mesh;
    const size_t vertCount = mesh.VertexCount();
    for (int idx : locator.triangleDenseVertices) {
        if (idx < 0 || static_cast<size_t>(idx) >= vertCount)
            return std::nullopt;
    }

    int denseFace = -1;
    if (!mesh.denseFaceIds.empty()) {
        for (size_t f = 0; f < mesh.denseFaceIds.size(); ++f) {
            if (mesh.denseFaceIds[f] == locator.faceId) {
                denseFace = static_cast<int>(f);
                break;
            }
        }
    } else if (locator.faceId.value < mesh.FaceCount()) {
        denseFace = static_cast<int>(locator.faceId.value);
    }
    if (denseFace < 0 || static_cast<size_t>(denseFace) >= mesh.FaceCount())
        return std::nullopt;

    const auto faceVerts = mesh.faces[static_cast<size_t>(denseFace)];
    for (int tv : locator.triangleDenseVertices) {
        if (std::find(faceVerts.begin(), faceVerts.end(), tv) == faceVerts.end())
            return std::nullopt;
    }

    const auto pos = [&](int idx) -> Vec3 {
        const size_t o = static_cast<size_t>(idx) * 3u;
        return {mesh.vertices[o], mesh.vertices[o + 1u], mesh.vertices[o + 2u]};
    };
    const Vec3 a = pos(locator.triangleDenseVertices[0]);
    const Vec3 b = pos(locator.triangleDenseVertices[1]);
    const Vec3 c = pos(locator.triangleDenseVertices[2]);

    TransferSurfaceLocator rebound = locator;
    rebound.localPosition = a * locator.barycentric.x +
                            b * locator.barycentric.y +
                            c * locator.barycentric.z;
    const Vec3 n = (b - a).Cross(c - a);
    rebound.localNormal = n.LengthSq() > 1.0e-12f ? SafeNormalize(n) : Vec3{0.0f, 1.0f, 0.0f};
    rebound.topologyRevision = snapshot.topologyRevision;
    rebound.positionRevision = snapshot.positionRevision;
    return rebound;
}

bool LandmarkPairMatchesSnapshots(const TransferLandmarkPair& pair,
                                  const TransferMeshSnapshot& source,
                                  const TransferMeshSnapshot& target) {
    return pair.source.meshId == source.meshId &&
           pair.target.meshId == target.meshId &&
           pair.source.topologyRevision == source.topologyRevision &&
           pair.source.positionRevision == source.positionRevision &&
           pair.target.topologyRevision == target.topologyRevision &&
           pair.target.positionRevision == target.positionRevision;
}

std::optional<TransferLandmarkPair> RebindLandmarkPair(
    const TransferLandmarkPair& pair,
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target) {
    auto reboundSource = RebindSurfaceLocator(source, pair.source);
    auto reboundTarget = RebindSurfaceLocator(target, pair.target);
    if (!reboundSource || !reboundTarget)
        return std::nullopt;
    TransferLandmarkPair out = pair;
    out.source = std::move(*reboundSource);
    out.target = std::move(*reboundTarget);
    return out;
}

} // namespace clay::transfer
