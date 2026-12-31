#include "TransferStaging.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>

namespace clay::transfer {
namespace {

size_t SlotCount(const IndexedMeshData& snapshot, PrimvarDomain domain) {
    switch (domain) {
        case PrimvarDomain::Constant: return 1u;
        case PrimvarDomain::Vertex:
        case PrimvarDomain::Varying:
            return snapshot.vertices.size() / 3u;
        case PrimvarDomain::Uniform: return snapshot.faces.size();
        case PrimvarDomain::FaceVarying:
            return snapshot.faces.TotalIndexCount();
    }
    return 0u;
}

std::vector<Vec3> BuildTargetSolveNormals(const TransferMeshSnapshot& target,
                                          std::span<const Vec3> positions) {
    std::vector<Vec3> normals(target.VertexCount(), Vec3{});
    if (!target.mesh) return normals;
    const auto pointAt = [&](int vertex) -> Vec3 {
        const size_t index = static_cast<size_t>(vertex);
        if (!positions.empty()) return positions[index];
        const size_t offset = index * 3u;
        return Vec3{target.mesh->vertices[offset],
                    target.mesh->vertices[offset + 1u],
                    target.mesh->vertices[offset + 2u]};
    };
    for (size_t face = 0; face < target.mesh->faces.size(); ++face) {
        const std::span<const int> vertices = target.mesh->faces[face];
        if (vertices.size() < 3u) continue;
        const Vec3 a = pointAt(vertices[0]);
        for (size_t corner = 1; corner + 1u < vertices.size(); ++corner) {
            const Vec3 b = pointAt(vertices[corner]);
            const Vec3 c = pointAt(vertices[corner + 1u]);
            const Vec3 areaNormal = (b - a).Cross(c - a);
            normals[static_cast<size_t>(vertices[0])] += areaNormal;
            normals[static_cast<size_t>(vertices[corner])] += areaNormal;
            normals[static_cast<size_t>(vertices[corner + 1u])] += areaNormal;
        }
    }
    for (Vec3& normal : normals) {
        normal = normal.LengthSq() > 1.0e-12f
            ? SafeNormalize(normal) : Vec3{0.0f, 1.0f, 0.0f};
    }
    return normals;
}

const CornerFloatSet* FindNormalSet(const IndexedMeshData& mesh) {
    for (const auto& set : mesh.cornerFloatSets) {
        if (set.componentCount == 3u && set.name.starts_with("normal:") &&
            set.IsValid(mesh.faces.size()) &&
            std::equal(set.loops.counts.begin(), set.loops.counts.end(), mesh.faces.counts.begin())) {
            return &set;
        }
    }
    return nullptr;
}

std::optional<Vec3> NormalAt(const CornerFloatSet& set, size_t face, size_t corner) {
    const auto loop = set.loops[face];
    if (corner >= loop.size() || loop[corner] < 0) return std::nullopt;
    const size_t offset = static_cast<size_t>(loop[corner]) * 3u;
    if (offset + 2u >= set.values.size()) return std::nullopt;
    const Vec3 n{set.values[offset], set.values[offset + 1u], set.values[offset + 2u]};
    if (!IsFinite(n) || n.LengthSq() <= 1.0e-12f)
        return std::nullopt;
    return SafeNormalize(n);
}

std::vector<Vec3> SmoothLocalNormals(const TransferMeshSnapshot& mesh) {
    return BuildTargetSolveNormals(mesh, {});
}

bool StageNormals(const TransferCorrespondenceMap& map,
                  std::span<const TransferSurfaceSample> samples,
                  TransferPositionStage& positions,
                  const TransferCancellation& isCancelled) {
    const auto& source = *map.Source().mesh;
    const auto& target = *map.Target().mesh;
    const auto* sourceSet = FindNormalSet(source);
    const auto* targetSet = FindNormalSet(target);
    std::vector<Vec3> sourceFallback;
    if (!sourceSet) sourceFallback = SmoothLocalNormals(map.Source());

    CornerFloatSet normals;
    if (targetSet) {
        normals = *targetSet;
    } else {
        normals.name = "normal:0:normals";
        normals.componentCount = 3u;
        normals.loops = target.faces;
        for (const auto n : SmoothLocalNormals(map.Target()))
            normals.values.insert(normals.values.end(), {n.x, n.y, n.z});
    }

    std::vector<int> indices(target.vertices.size() / 3u, -1);
    const Mat4 sourceNormalToSolve = map.SourceLocalToSolve().Inverse().Transpose();
    const Mat4 solveNormalToTarget = map.TargetLocalToSolve().Transpose();

    for (size_t vertex = 0; vertex < samples.size(); ++vertex) {
        if ((vertex & 255u) == 0u && isCancelled && isCancelled()) return false;
        const auto& sample = samples[vertex];
        if (!sample.accepted) continue;
        const auto face = source.faces[static_cast<size_t>(sample.sourceDenseFace)];
        const std::array<float, 3> weights{
            sample.barycentric.x, sample.barycentric.y, sample.barycentric.z};
        Vec3 blended{};
        for (size_t corner = 0; corner < 3u; ++corner) {
            const int sourceVertex = sample.sourceTriangleDenseVertices[corner];
            std::optional<Vec3> authored;
            if (sourceSet) {
                const auto found = std::find(face.begin(), face.end(), sourceVertex);
                if (found != face.end()) {
                    authored = NormalAt(
                        *sourceSet,
                        static_cast<size_t>(sample.sourceDenseFace),
                        static_cast<size_t>(std::distance(face.begin(), found)));
                }
            }
            if (!authored && sourceFallback.empty())
                sourceFallback = SmoothLocalNormals(map.Source());
            Vec3 n = sourceNormalToSolve.TransformVector(
                authored ? *authored : sourceFallback[static_cast<size_t>(sourceVertex)]);
            if (n.LengthSq() > 1.0e-12f) blended += SafeNormalize(n) * weights[corner];
        }
        const Vec3 local = solveNormalToTarget.TransformVector(blended);
        if (local.LengthSq() <= 1.0e-12f) continue;
        const Vec3 n = SafeNormalize(local);
        const size_t index = targetSet ? normals.values.size() / 3u : vertex;
        indices[vertex] = static_cast<int>(index);
        if (targetSet) {
            normals.values.insert(normals.values.end(), {n.x, n.y, n.z});
        } else {
            normals.values[index * 3u] = n.x;
            normals.values[index * 3u + 1u] = n.y;
            normals.values[index * 3u + 2u] = n.z;
        }
        ++positions.transferredNormalCount;
    }

    std::vector<Vec3> targetFallback;
    for (size_t face = 0; face < target.faces.size(); ++face) {
        const auto vertices = target.faces[face];
        for (size_t corner = 0; corner < vertices.size(); ++corner) {
            const int index = indices[static_cast<size_t>(vertices[corner])];
            const size_t slot = static_cast<size_t>(normals.loops.offsets[face]) + corner;
            if (index >= 0) {
                normals.loops.indices[slot] = index;
            } else if (!NormalAt(normals, face, corner)) {
                if (targetFallback.empty()) targetFallback = SmoothLocalNormals(map.Target());
                const Vec3 n = targetFallback[static_cast<size_t>(vertices[corner])];
                normals.loops.indices[slot] = static_cast<int>(normals.values.size() / 3u);
                normals.values.insert(normals.values.end(), {n.x, n.y, n.z});
            }
        }
    }
    if (positions.transferredNormalCount < samples.size()) {
        positions.warnings.push_back(
            std::to_string(samples.size() - positions.transferredNormalCount) +
            " unmatched vertex normals retain target shading.");
    }

    std::vector<int> remap(normals.values.size() / 3u, -1);
    std::vector<float> compact;
    compact.reserve(normals.loops.indices.size() * 3u);
    for (int& index : normals.loops.indices) {
        const size_t old = static_cast<size_t>(index);
        if (remap[old] < 0) {
            remap[old] = static_cast<int>(compact.size() / 3u);
            compact.insert(compact.end(),
                           normals.values.begin() + static_cast<std::ptrdiff_t>(old * 3u),
                           normals.values.begin() + static_cast<std::ptrdiff_t>(old * 3u + 3u));
        }
        index = remap[old];
    }
    normals.values = std::move(compact);
    positions.normals = std::move(normals);
    return true;
}

const IndexedPrimvar* FindPrimvar(
    const IndexedMeshData& snapshot,
    const std::string& name,
    PrimvarDomain domain) {
    const auto found = std::find_if(
        snapshot.primvars.begin(), snapshot.primvars.end(),
        [&](const IndexedPrimvar& primvar) {
            return primvar.descriptor.name == name &&
                   primvar.descriptor.domain == domain;
        });
    return found == snapshot.primvars.end() ? nullptr : &*found;
}

IndexedPrimvar MakeTargetPrimvar(
    PrimvarDescriptor descriptor,
    std::string targetName,
    size_t slotCount) {
    descriptor.name = std::move(targetName);
    IndexedPrimvar result;
    result.descriptor = std::move(descriptor);
    result.assigned.assign(slotCount, 0u);
    const size_t valueCount = slotCount * result.ValueWidth();
    if (result.descriptor.valueType == PrimvarValueType::Float)
        result.floatValues.assign(valueCount, 0.0f);
    else
        result.intValues.assign(valueCount, 0);
    return result;
}

bool DescriptorsCompatible(const PrimvarDescriptor& source,
                           const PrimvarDescriptor& target) {
    return source.domain == target.domain &&
           source.valueType == target.valueType &&
           source.componentCount == target.componentCount &&
           source.elementSize == target.elementSize &&
           source.role == target.role &&
           source.transferPolicy == target.transferPolicy;
}

std::vector<size_t> FaceCornerOffsets(const IndexedMeshData& snapshot) {
    std::vector<size_t> offsets(snapshot.faces.size() + 1u, 0u);
    for (size_t face = 0; face < snapshot.faces.size(); ++face)
        offsets[face + 1u] = offsets[face] + snapshot.faces[face].size();
    return offsets;
}

std::array<size_t, 3> SourceSlots(
    const IndexedMeshData& source,
    const IndexedPrimvar& primvar,
    const TransferSurfaceSample& sample,
    const std::vector<size_t>& faceCornerOffsets) {
    std::array<size_t, 3> slots{};
    switch (primvar.descriptor.domain) {
        case PrimvarDomain::Constant:
            return {0u, 0u, 0u};
        case PrimvarDomain::Vertex:
        case PrimvarDomain::Varying:
            return {static_cast<size_t>(sample.sourceTriangleDenseVertices[0]),
                    static_cast<size_t>(sample.sourceTriangleDenseVertices[1]),
                    static_cast<size_t>(sample.sourceTriangleDenseVertices[2])};
        case PrimvarDomain::Uniform: {
            const size_t slot = static_cast<size_t>(sample.sourceDenseFace);
            return {slot, slot, slot};
        }
        case PrimvarDomain::FaceVarying:
            break;
    }

    if (sample.sourceDenseFace < 0 ||
        static_cast<size_t>(sample.sourceDenseFace) >= source.faces.size()) {
        return {static_cast<size_t>(-1), static_cast<size_t>(-1),
                static_cast<size_t>(-1)};
    }
    const size_t face = static_cast<size_t>(sample.sourceDenseFace);
    const std::span<const int> faceVertices = source.faces[face];
    for (size_t triangleCorner = 0; triangleCorner < 3u; ++triangleCorner) {
        const auto found = std::find(
            faceVertices.begin(), faceVertices.end(),
            sample.sourceTriangleDenseVertices[triangleCorner]);
        slots[triangleCorner] = found == faceVertices.end()
            ? static_cast<size_t>(-1)
            : faceCornerOffsets[face] +
                  static_cast<size_t>(std::distance(faceVertices.begin(), found));
    }
    return slots;
}

bool SamplePrimvar(const IndexedMeshData& source,
                   const IndexedPrimvar& primvar,
                   const TransferSurfaceSample& sample,
                   const std::vector<size_t>& faceCornerOffsets,
                   IndexedPrimvar& target,
                   size_t targetSlot) {
    if (!sample.accepted || targetSlot >= target.assigned.size()) return false;
    const std::array<size_t, 3> sourceSlots =
        SourceSlots(source, primvar, sample, faceCornerOffsets);
    const std::array<float, 3> weights{
        sample.barycentric.x, sample.barycentric.y, sample.barycentric.z};
    const size_t width = primvar.ValueWidth();
    const size_t targetOffset = targetSlot * width;
    const bool interpolate =
        primvar.descriptor.valueType == PrimvarValueType::Float &&
        primvar.descriptor.transferPolicy != PrimvarTransferPolicy::Copy;

    if (interpolate) {
        float weightSum = 0.0f;
        for (size_t corner = 0; corner < 3u; ++corner) {
            const size_t sourceSlot = sourceSlots[corner];
            if (sourceSlot >= primvar.assigned.size() ||
                primvar.assigned[sourceSlot] == 0u) {
                continue;
            }
            const size_t sourceOffset = sourceSlot * width;
            if (sourceOffset + width > primvar.floatValues.size()) continue;
            for (size_t component = 0; component < width; ++component) {
                target.floatValues[targetOffset + component] +=
                    primvar.floatValues[sourceOffset + component] * weights[corner];
            }
            weightSum += weights[corner];
        }
        if (weightSum <= std::numeric_limits<float>::epsilon()) return false;
        for (size_t component = 0; component < width; ++component)
            target.floatValues[targetOffset + component] /= weightSum;
        target.assigned[targetSlot] = 1u;
        return true;
    }

    size_t nearestCorner = 0u;
    for (size_t corner = 1u; corner < 3u; ++corner) {
        if (weights[corner] > weights[nearestCorner]) nearestCorner = corner;
    }
    const size_t sourceSlot = sourceSlots[nearestCorner];
    if (sourceSlot >= primvar.assigned.size() ||
        primvar.assigned[sourceSlot] == 0u) {
        return false;
    }
    const size_t sourceOffset = sourceSlot * width;
    if (primvar.descriptor.valueType == PrimvarValueType::Float) {
        if (sourceOffset + width > primvar.floatValues.size()) return false;
        std::copy_n(primvar.floatValues.begin() + static_cast<std::ptrdiff_t>(sourceOffset),
                    width,
                    target.floatValues.begin() + static_cast<std::ptrdiff_t>(targetOffset));
    } else {
        if (sourceOffset + width > primvar.intValues.size()) return false;
        std::copy_n(primvar.intValues.begin() + static_cast<std::ptrdiff_t>(sourceOffset),
                    width,
                    target.intValues.begin() + static_cast<std::ptrdiff_t>(targetOffset));
    }
    target.assigned[targetSlot] = 1u;
    return true;
}

TransferSurfaceSample QueryTargetFace(
    const TransferCorrespondenceMap& map,
    const TransferMeshSnapshot& target,
    size_t face,
    std::span<const Vec3> targetPositions,
    std::span<const TransferSurfaceSample> vertexSamples) {
    const std::span<const int> vertices = target.mesh->faces[face];
    if (vertices.empty()) return {};
    Vec3 centroid{};
    for (int vertex : vertices)
        centroid += targetPositions[static_cast<size_t>(vertex)];
    centroid /= static_cast<float>(vertices.size());
    TransferSurfaceSample center = map.QueryTargetPoint(centroid);

    std::map<int, std::pair<size_t, float>> votes;
    const auto vote = [&](const TransferSurfaceSample& sample) {
        if (!sample.accepted) return;
        auto& entry = votes[sample.sourceDenseFace];
        ++entry.first;
        entry.second += sample.confidence;
    };
    vote(center);
    const size_t supportCount = std::min<size_t>(vertices.size(), 8u);
    for (size_t corner = 0; corner < supportCount; ++corner)
        vote(vertexSamples[static_cast<size_t>(vertices[corner])]);
    if (votes.empty()) return center;
    const auto best = std::max_element(
        votes.begin(), votes.end(), [](const auto& lhs, const auto& rhs) {
            if (lhs.second.first != rhs.second.first)
                return lhs.second.first < rhs.second.first;
            if (lhs.second.second != rhs.second.second)
                return lhs.second.second < rhs.second.second;
            return lhs.first > rhs.first;
        });
    if (center.accepted && center.sourceDenseFace == best->first) return center;
    for (size_t corner = 0; corner < supportCount; ++corner) {
        const TransferSurfaceSample& sample =
            vertexSamples[static_cast<size_t>(vertices[corner])];
        if (sample.accepted && sample.sourceDenseFace == best->first)
            return sample;
    }
    return center;
}

std::optional<TransferPrimvarProduct> StagePrimvar(
    const TransferCorrespondenceMap& map,
    const TransferPrimvarSelection& selection,
    std::span<const Vec3> targetPositions,
    std::span<const TransferSurfaceSample> vertexSamples,
    const std::vector<size_t>& sourceFaceCornerOffsets,
    const TransferCancellation& isCancelled,
    std::string* error) {
    const auto& source = *map.Source().mesh;
    const auto& target = *map.Target().mesh;
    const IndexedPrimvar* sourcePrimvar =
        FindPrimvar(source, selection.sourceName, selection.sourceDomain);
    if (!sourcePrimvar) {
        if (error) *error = "Source primvar is missing: " + selection.sourceName;
        return std::nullopt;
    }
    std::string unavailable;
    if (!IsGenericTransferablePrimvar(sourcePrimvar->descriptor, &unavailable)) {
        if (error) *error = selection.sourceName + ": " + unavailable;
        return std::nullopt;
    }
    if (!sourcePrimvar->IsValid(SlotCount(source, selection.sourceDomain))) {
        if (error) *error = "Source primvar storage is invalid: " + selection.sourceName;
        return std::nullopt;
    }

    const std::string targetName = selection.conflict == TransferPrimvarConflict::Rename
        ? selection.targetName : selection.sourceName;
    if (targetName.empty()) {
        if (error) *error = "Renamed primvar requires a non-empty target name.";
        return std::nullopt;
    }
    const IndexedPrimvar* conflict = FindPrimvar(target, targetName, selection.sourceDomain);
    TransferPrimvarProduct product;
    product.sourceName = selection.sourceName;
    product.targetName = targetName;
    product.targetSlotCount = SlotCount(target, selection.sourceDomain);
    if (selection.conflict == TransferPrimvarConflict::Skip && conflict) {
        product.skipped = true;
        product.warning = "Skipped existing target primvar " + targetName + ".";
        return product;
    }
    if (selection.conflict == TransferPrimvarConflict::Rename && conflict) {
        if (error) *error = "Renamed target primvar already exists: " + targetName;
        return std::nullopt;
    }
    if (selection.conflict == TransferPrimvarConflict::Replace && conflict &&
        !DescriptorsCompatible(sourcePrimvar->descriptor, conflict->descriptor)) {
        if (error) {
            *error = "Existing target primvar has an incompatible descriptor: " + targetName;
        }
        return std::nullopt;
    }

    product.primvar = MakeTargetPrimvar(
        sourcePrimvar->descriptor, targetName, product.targetSlotCount);
    if (selection.sourceDomain == PrimvarDomain::Constant) {
        TransferSurfaceSample sample;
        sample.accepted = true;
        sample.sourceDenseFace = 0;
        sample.sourceTriangleDenseVertices = {0, 0, 0};
        sample.barycentric = {1.0f, 0.0f, 0.0f};
        if (SamplePrimvar(source, *sourcePrimvar, sample,
                          sourceFaceCornerOffsets, product.primvar, 0u)) {
            product.transferredSlotCount = 1u;
        }
        return product;
    }

    if (selection.sourceDomain == PrimvarDomain::Vertex ||
        selection.sourceDomain == PrimvarDomain::Varying) {
        for (size_t vertex = 0; vertex < target.vertices.size() / 3u; ++vertex) {
            if ((vertex & 255u) == 0u && isCancelled && isCancelled())
                return std::nullopt;
            if (SamplePrimvar(source, *sourcePrimvar, vertexSamples[vertex],
                              sourceFaceCornerOffsets, product.primvar, vertex)) {
                ++product.transferredSlotCount;
            }
        }
    } else if (selection.sourceDomain == PrimvarDomain::Uniform) {
        for (size_t face = 0; face < target.faces.size(); ++face) {
            if ((face & 127u) == 0u && isCancelled && isCancelled())
                return std::nullopt;
            const TransferSurfaceSample sample = QueryTargetFace(
                map, map.Target(), face, targetPositions, vertexSamples);
            if (SamplePrimvar(source, *sourcePrimvar, sample,
                              sourceFaceCornerOffsets, product.primvar, face)) {
                ++product.transferredSlotCount;
            }
        }
    } else {
        size_t targetCorner = 0u;
        for (size_t face = 0; face < target.faces.size(); ++face) {
            for (int vertex : target.faces[face]) {
                if ((targetCorner & 255u) == 0u && isCancelled && isCancelled())
                    return std::nullopt;
                if (SamplePrimvar(
                        source, *sourcePrimvar,
                        vertexSamples[static_cast<size_t>(vertex)],
                        sourceFaceCornerOffsets, product.primvar, targetCorner)) {
                    ++product.transferredSlotCount;
                }
                ++targetCorner;
            }
        }
    }
    if (product.transferredSlotCount < product.targetSlotCount) {
        product.warning = std::to_string(
            product.targetSlotCount - product.transferredSlotCount) +
            " target slots remain unassigned.";
    }
    return product;
}

} // namespace

bool IsGenericTransferablePrimvar(
    const PrimvarDescriptor& descriptor,
    std::string* unavailableReason) {
    const auto reject = [&](const char* reason) {
        if (unavailableReason) *unavailableReason = reason;
        return false;
    };
    if (!descriptor.IsValid()) return reject("Descriptor is invalid.");
    if (descriptor.role == PrimvarRole::TexCoord)
        return reject("UV data is owned by the dedicated texture/UV workflow.");
    if (descriptor.role == PrimvarRole::Normal)
        return reject("Normal data is owned by the dedicated normal workflow.");
    if (descriptor.role == PrimvarRole::SkinJointIndices ||
        descriptor.role == PrimvarRole::SkinJointWeights ||
        descriptor.transferPolicy == PrimvarTransferPolicy::SkinWeights) {
        return reject(
            "Skin data is not supported by Transfer. Use the Skin Editor's "
            "coincident-mesh weight transfer.");
    }
    return true;
}

TransferStageResult StageTransferProducts(
    const TransferCorrespondenceMap& map,
    bool transferPositions,
    bool transferNormals,
    std::span<const TransferPrimvarSelection> primvars,
    const TransferCancellation& isCancelled) {
    TransferStageResult result;
    if (!map.Source().mesh || !map.Target().mesh) {
        result.error = "Transfer staging requires valid source and target snapshots.";
        return result;
    }
    if (!transferPositions && !transferNormals && primvars.empty()) {
        result.error = "Transfer staging requires at least one product.";
        return result;
    }
    std::set<std::pair<int, std::string>> targetPrimvars;
    for (const TransferPrimvarSelection& selection : primvars) {
        const std::string targetName =
            selection.conflict == TransferPrimvarConflict::Rename
                ? selection.targetName : selection.sourceName;
        if (!targetPrimvars.emplace(
                static_cast<int>(selection.sourceDomain), targetName).second) {
            result.error = "More than one selected primvar writes " +
                           targetName + " in the same domain.";
            return result;
        }
    }

    const std::span<const Vec3> targetPositions = map.SolvedTargetPositions();
    std::vector<TransferSurfaceSample> vertexSamples;
    const bool needsSamples = !primvars.empty() || transferNormals;
    if (needsSamples) {
        const auto targetNormals = BuildTargetSolveNormals(map.Target(), targetPositions);
        vertexSamples = map.QueryTargetPoints(targetPositions, targetNormals, isCancelled);
    }
    if (needsSamples && vertexSamples.size() != targetPositions.size()) {
        result.cancelled = isCancelled && isCancelled();
        if (!result.cancelled)
            result.error = "Transfer staging did not produce every target sample.";
        return result;
    }

    if (transferPositions || transferNormals) {
        TransferPositionStage positions;
        positions.targetVertexCount = targetPositions.size();
        if (transferPositions) {
            positions.targetLocalPositions.reserve(positions.targetVertexCount);
            positions.assigned.assign(positions.targetVertexCount, 1u);
            const Mat4 solveToTarget = map.SolveToTargetLocal();
            for (size_t vertex = 0; vertex < positions.targetVertexCount; ++vertex) {
                if ((vertex & 255u) == 0u && isCancelled && isCancelled()) {
                    result.cancelled = true;
                    return result;
                }
                positions.targetLocalPositions.push_back(
                    solveToTarget.TransformPoint(targetPositions[vertex]));
            }
            positions.transferredVertexCount = positions.targetVertexCount;
            positions.coverage = positions.targetVertexCount == 0u ? 0.0f : 1.0f;
        }
        if (transferNormals && !StageNormals(map, vertexSamples, positions, isCancelled)) {
            result.cancelled = true;
            return result;
        }
        result.positions = std::move(positions);
    }

    if (!primvars.empty()) {
        TransferPrimvarStage stage;
        stage.products.reserve(primvars.size());
        const std::vector<size_t> sourceFaceCornerOffsets = FaceCornerOffsets(*map.Source().mesh);
        for (const TransferPrimvarSelection& selection : primvars) {
            if (isCancelled && isCancelled()) {
                result.cancelled = true;
                return result;
            }
            std::string error;
            std::optional<TransferPrimvarProduct> product = StagePrimvar(
                map, selection, targetPositions, vertexSamples,
                sourceFaceCornerOffsets, isCancelled, &error);
            if (!product) {
                if (isCancelled && isCancelled()) result.cancelled = true;
                else result.error = error.empty()
                    ? "Primvar transfer staging failed." : std::move(error);
                return result;
            }
            stage.transferredSlotCount += product->transferredSlotCount;
            stage.targetSlotCount += product->targetSlotCount;
            if (!product->warning.empty())
                stage.warnings.push_back(product->sourceName + ": " + product->warning);
            stage.products.push_back(std::move(*product));
        }
        const bool hasTransferredProduct = std::any_of(
            stage.products.begin(), stage.products.end(),
            [](const TransferPrimvarProduct& product) { return !product.skipped; });
        if (!hasTransferredProduct && !result.positions) {
            result.error =
                "Every selected primvar was skipped; no target changes were staged.";
            return result;
        }
        result.primvars = std::move(stage);
    }
    return result;
}

std::vector<float> BuildTransferErrorColors(
    const TransferCorrespondenceMap& map,
    const TransferCancellation& isCancelled) {
    BoundingBox3 bounds;
    for (const auto& p : map.SourcePositions()) bounds.Expand(p);
    const float redDistance = std::max(bounds.Extent().Length() * 0.05f, 1.0e-5f);
    std::vector<float> colors;
    colors.reserve(map.SolvedTargetPositions().size() * 4u);
    size_t vertex = 0u;
    for (const auto& p : map.SolvedTargetPositions()) {
        if ((vertex++ & 255u) == 0u && isCancelled && isCancelled()) return {};
        const auto closest = map.SourceSurface().FindClosestPoint(p);
        const float error = closest ? std::clamp(closest->distance / redDistance, 0.0f, 1.0f) : 1.0f;
        colors.insert(colors.end(), {error, 0.25f * (1.0f - error), 1.0f - error, 1.0f});
    }
    return colors;
}

IndexedMeshData BuildStagedTargetPreview(
    const TransferMeshSnapshot& target,
    const TransferPositionStage* positions,
    const TransferPrimvarStage* primvars,
    std::span<const Vec3> solvedTargetPositions,
    Mat4 solveToTargetLocal,
    bool previewPositions) {
    if (!target.mesh) return {};
    IndexedMeshData preview = target.mesh->Copy();
    if (positions && positions->normals) {
        std::erase_if(preview.cornerFloatSets, [](const auto& set) {
            return set.name.starts_with("normal:");
        });
        preview.cornerFloatSets.push_back(*positions->normals);
    }
    if (previewPositions && positions &&
        positions->targetLocalPositions.size() == target.VertexCount()) {
        for (size_t vertex = 0; vertex < target.VertexCount(); ++vertex) {
            const Vec3 position = positions->targetLocalPositions[vertex];
            preview.vertices[vertex * 3u] = position.x;
            preview.vertices[vertex * 3u + 1u] = position.y;
            preview.vertices[vertex * 3u + 2u] = position.z;
        }
    } else if (previewPositions && solvedTargetPositions.size() == target.VertexCount()) {
        for (size_t vertex = 0; vertex < target.VertexCount(); ++vertex) {
            const Vec3 position = solveToTargetLocal.TransformPoint(solvedTargetPositions[vertex]);
            preview.vertices[vertex * 3u] = position.x;
            preview.vertices[vertex * 3u + 1u] = position.y;
            preview.vertices[vertex * 3u + 2u] = position.z;
        }
    }
    if (primvars) {
        for (const TransferPrimvarProduct& product : primvars->products) {
            if (product.skipped) continue;
            std::erase_if(preview.primvars,
                          [&](const IndexedPrimvar& existing) {
                              return existing.descriptor.name == product.targetName &&
                                     existing.descriptor.domain == product.primvar.descriptor.domain;
                          });
            preview.primvars.push_back(product.primvar);
        }
    }
    return preview;
}

} // namespace clay::transfer
