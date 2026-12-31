#include "meshing/RetopoMeshBuilder.h"

#include "tool/RetopoGeometry.h"

#include <algorithm>
#include <optional>

namespace clay::retopo {
namespace {

uint64_t AnchorVertexKey(int anchorId) {
    return 0x8000000000000000ULL | static_cast<uint32_t>(anchorId);
}

uint64_t SegmentVertexKey(int segmentId, int sampleIndex) {
    return (static_cast<uint64_t>(static_cast<uint32_t>(segmentId)) << 32U) | static_cast<uint32_t>(sampleIndex);
}

} // namespace

RetopoMeshBuilder::RetopoMeshBuilder(MeshingGuideView                                        guides,
                                     const std::unordered_map<int, RetopoSegmentSamplePlan>& segmentSamples)
    : guides_(guides), segmentSamples_(segmentSamples) {}

int RetopoMeshBuilder::BoundaryVertex(const Segment& segment, int canonicalIndex) {
    const int divisions = DivisionCount(segment.id);
    canonicalIndex      = std::clamp(canonicalIndex, 0, divisions);

    if (canonicalIndex == 0) {
        const int vertex = AnchorVertex(segment.anchorA);
        return vertex;
    }
    if (canonicalIndex == divisions) {
        const int vertex = AnchorVertex(segment.anchorB);
        return vertex;
    }

    const uint64_t key   = SegmentVertexKey(segment.id, canonicalIndex);
    const auto     found = vertexByKey_.find(key);
    if (found != vertexByKey_.end()) {
        return found->second;
    }

    SurfacePoint sample =
        SampleSegmentSurfacePoint(segment, static_cast<float>(canonicalIndex) / static_cast<float>(divisions));
    RetopoMeshVertexBinding binding;
    bool                    locked    = false;
    const auto              foundPlan = segmentSamples_.find(segment.id);
    if (foundPlan != segmentSamples_.end() && canonicalIndex >= 0 &&
        static_cast<size_t>(canonicalIndex) < foundPlan->second.samples.size()) {
        const RetopoSegmentSample& planned = foundPlan->second.samples[static_cast<size_t>(canonicalIndex)];
        sample                             = planned.point;
        binding                            = planned.binding;
        locked                             = planned.locked;
    }
    const int vertex  = AddVertex(sample, true, locked || binding.existingVertex.IsValid(), binding);
    vertexByKey_[key] = vertex;
    return vertex;
}

int RetopoMeshBuilder::ProjectedInteriorVertex(const SurfacePoint& point) {
    return AddVertex(point, false, false);
}

void RetopoMeshBuilder::RestoreInteriorSurfacePoint(int index, const SurfacePoint& point) {
    if (index < 0 || static_cast<size_t>(index) >= vertices_.size() || IsBoundaryVertex(index))
        return;
    vertices_[static_cast<size_t>(index)]      = point.world;
    surfacePoints_[static_cast<size_t>(index)] = point;
}

std::vector<int> RetopoMeshBuilder::SegmentSamples(int segmentId, int fromAnchor) {
    const Segment* segment = FindSegment(guides_, segmentId);
    if (!segment)
        return {};
    const int        divisions = DivisionCount(segmentId);
    std::vector<int> samples;
    samples.reserve(static_cast<size_t>(divisions) + 1u);
    const bool forward = fromAnchor == segment->anchorA;
    for (int i = 0; i <= divisions; ++i) {
        const int canonical = forward ? i : divisions - i;
        samples.push_back(BoundaryVertex(*segment, canonical));
    }
    return samples;
}

bool RetopoMeshBuilder::IsBoundaryVertex(int index) const {
    return index >= 0 && static_cast<size_t>(index) < boundaryVertices_.size() &&
           boundaryVertices_[static_cast<size_t>(index)];
}

void RetopoMeshBuilder::TruncateVertices(size_t count) {
    if (count >= vertices_.size())
        return;
    vertices_.resize(count);
    vertexBindings_.resize(count);
    surfacePoints_.resize(count);
    boundaryVertices_.resize(count);
    lockedVertices_.resize(count);
}

bool RetopoMeshBuilder::IsLockedVertex(int index) const {
    return index >= 0 && static_cast<size_t>(index) < lockedVertices_.size() &&
           lockedVertices_[static_cast<size_t>(index)];
}

const Segment* RetopoMeshBuilder::GuideSegment(int id) const {
    return FindSegment(guides_, id);
}

int RetopoMeshBuilder::DivisionCount(int segmentId) const {
    const auto found = segmentSamples_.find(segmentId);
    return found == segmentSamples_.end() ? 1 : found->second.DivisionCount();
}

int RetopoMeshBuilder::AnchorVertex(int anchorId) {
    const uint64_t key   = AnchorVertexKey(anchorId);
    const auto     found = vertexByKey_.find(key);
    if (found != vertexByKey_.end())
        return found->second;

    const Anchor* anchor = FindAnchor(guides_, anchorId);
    if (!anchor)
        return -1;
    RetopoMeshVertexBinding binding;
    if (anchor->boundaryVertex.IsValid()) {
        binding.existingVertex = anchor->boundaryVertex;
    } else if (anchor->point.boundaryVertex.IsValid()) {
        binding.existingVertex = anchor->point.boundaryVertex;
    } else if (anchor->boundaryEdge.IsValid()) {
        binding.boundaryEdge  = anchor->boundaryEdge;
        binding.boundaryEdgeT = anchor->boundaryEdgeT;
    }
    const int vertex  = AddVertex(ResolveAnchorSurfacePoint(guides_, *anchor), true, true, binding);
    vertexByKey_[key] = vertex;
    return vertex;
}

int RetopoMeshBuilder::AddVertex(SurfacePoint point, bool boundary, bool locked, RetopoMeshVertexBinding binding) {
    const int index = static_cast<int>(vertices_.size());
    vertices_.push_back(point.world);
    vertexBindings_.push_back(binding);
    surfacePoints_.push_back(point);
    boundaryVertices_.push_back(boundary);
    lockedVertices_.push_back(locked);
    return index;
}

} // namespace clay::retopo
