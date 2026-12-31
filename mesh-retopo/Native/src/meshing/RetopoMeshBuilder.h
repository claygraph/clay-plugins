#pragma once

#include "meshing/RetopoMeshing.h"

#include <cstdint>
#include <unordered_map>

namespace clay::retopo {

class RetopoSurfaceProjector;

class RetopoMeshBuilder {
public:
    RetopoMeshBuilder(MeshingGuideView guides, const std::unordered_map<int, RetopoSegmentSamplePlan>& segmentSamples);

    int              BoundaryVertex(const Segment& segment, int canonicalIndex);
    int              ProjectedInteriorVertex(const SurfacePoint& point);
    void             RestoreInteriorSurfacePoint(int index, const SurfacePoint& point);
    std::vector<int> SegmentSamples(int segmentId, int fromAnchor);
    const Segment*   GuideSegment(int id) const;

    const std::vector<Vec3>&                    Vertices() const { return vertices_; }
    const std::vector<RetopoMeshVertexBinding>& VertexBindings() const { return vertexBindings_; }
    const SurfacePoint& SurfacePointAt(int index) const { return surfacePoints_[static_cast<size_t>(index)]; }
    size_t              VertexCount() const { return vertices_.size(); }
    void                TruncateVertices(size_t count);

    bool IsBoundaryVertex(int index) const;
    bool IsLockedVertex(int index) const;

private:
    int DivisionCount(int segmentId) const;
    int AnchorVertex(int anchorId);
    int AddVertex(SurfacePoint point, bool boundary, bool locked, RetopoMeshVertexBinding binding = {});

    MeshingGuideView                                        guides_;
    const std::unordered_map<int, RetopoSegmentSamplePlan>& segmentSamples_;
    std::unordered_map<uint64_t, int>                       vertexByKey_;
    std::vector<Vec3>                                       vertices_;
    std::vector<RetopoMeshVertexBinding>                    vertexBindings_;
    std::vector<SurfacePoint>                               surfacePoints_;
    std::vector<bool>                                       boundaryVertices_;
    std::vector<bool>                                       lockedVertices_;
};

} // namespace clay::retopo
