#include "tool/RetopoGuideModel.h"

#include "tool/RetopoConstants.h"
#include "tool/RetopoCurveProcessor.h"
#include "tool/RetopoGeometry.h"
#include "meshing/RetopoTopology.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace clay::retopo {

namespace {

bool SameSurfaceLocation(const SurfacePoint& a, const SurfacePoint& b) {
    const float magnitude = std::max({std::abs(a.world.x), std::abs(a.world.y),
                                      std::abs(a.world.z), std::abs(b.world.x),
                                      std::abs(b.world.y), std::abs(b.world.z)});
    const float tolerance = std::max(1e-6f, magnitude * std::numeric_limits<float>::epsilon() * 2.0f);
    return a.objectId == b.objectId &&
           (!HasUsableNormal(a) || !HasUsableNormal(b) || a.normal.Dot(b.normal) >= 0.0f) &&
           SurfacePointNear(a, b, tolerance);
}

bool ClosedControlsAreNondegenerate(const std::vector<SurfacePoint>& controls) {
    if (controls.size() < 4u)
        return false;
    const Vec3 start = controls.front().world;
    Vec3 chord{};
    for (const auto& point : controls) {
        if (!IsFinite(point.world))
            return false;
        const Vec3 delta = point.world - start;
        if (delta.LengthSq() > chord.LengthSq())
            chord = delta;
    }
    const float epsilonSq = kMinSegmentLength * kMinSegmentLength;
    if (chord.LengthSq() <= epsilonSq)
        return false;
    for (const auto& point : controls)
        if (chord.Cross(point.world - start).LengthSq() >
            epsilonSq * chord.LengthSq())
            return true;
    return false;
}

SurfacePoint WithSurfaceFrameFromSegment(const SurfacePoint& point,
                                         const Segment& segment,
                                         float segmentT) {
    if (HasUsableNormal(point))
        return point;

    SurfacePoint resolved = SampleSegmentRenderPoint(segment, segmentT);
    resolved.world = point.world;
    return resolved;
}

void FillMissingSurfaceFrame(SurfacePoint& target,
                             const SurfacePoint& source) {
    if (HasUsableNormal(target) || !HasUsableNormal(source))
        return;

    const Vec3 world = target.world;
    target = source;
    target.world = world;
}

float SegmentControlLength(const Segment& segment) {
    if (segment.controls.size() >= 2u) {
        float length = 0.0f;
        for (size_t i = 0; i + 1u < segment.controls.size(); ++i)
            length += Distance(segment.controls[i].world,
                segment.controls[i + 1u].world);
        if (length > 1.0e-6f)
            return length;
    }

    if (segment.renderPoints.size() >= 2u) {
        float length = 0.0f;
        for (size_t i = 0; i + 1u < segment.renderPoints.size(); ++i)
            length += Distance(segment.renderPoints[i],
                segment.renderPoints[i + 1u]);
        if (length > 1.0e-6f)
            return length;
    }

    return 1.0f;
}

std::pair<size_t, float> SegmentControlSplitByLength(
    const std::vector<SurfacePoint>& controls,
    float segmentT) {
    if (controls.size() < 2u)
        return {0u, 0.0f};

    float totalLength = 0.0f;
    for (size_t i = 0; i + 1u < controls.size(); ++i)
        totalLength += Distance(controls[i].world, controls[i + 1u].world);

    if (totalLength <= 1.0e-6f) {
        const float scaled =
            RetopoClamp01(segmentT) * static_cast<float>(controls.size() - 1u);
        const size_t index =
            std::min(controls.size() - 2u,
                     static_cast<size_t>(std::floor(scaled)));
        return {index, scaled - static_cast<float>(index)};
    }

    const float target = RetopoClamp01(segmentT) * totalLength;
    float walked = 0.0f;
    for (size_t i = 0; i + 1u < controls.size(); ++i) {
        const float length = Distance(controls[i].world, controls[i + 1u].world);
        if (length <= 1.0e-6f)
            continue;
        if (walked + length >= target) {
            return {i, RetopoClamp01((target - walked) / length)};
        }
        walked += length;
    }

    return {controls.size() - 2u, 1.0f};
}

std::pair<size_t, float> SegmentRenderSplitByParameter(
    const std::vector<Vec3>& renderPoints,
    float segmentT) {
    if (renderPoints.size() < 2u)
        return {0u, 0.0f};

    const float scaled =
        RetopoClamp01(segmentT) * static_cast<float>(renderPoints.size() - 1u);
    const size_t index =
        std::min(renderPoints.size() - 2u,
                 static_cast<size_t>(std::floor(scaled)));
    return {index, scaled - static_cast<float>(index)};
}

SurfacePoint SampleRenderPointSurfacePoint(const Segment& segment,
                                           size_t renderIndex) {
    if (segment.renderPoints.empty())
        return {};

    const size_t clampedIndex =
        std::min(renderIndex, segment.renderPoints.size() - 1u);
    const float t = segment.renderPoints.size() > 1u
        ? static_cast<float>(clampedIndex) /
              static_cast<float>(segment.renderPoints.size() - 1u)
        : 0.0f;
    SurfacePoint point = SampleSegmentRenderPoint(segment, t);
    point.world = segment.renderPoints[clampedIndex];
    return point;
}

void PushDistinctControl(std::vector<SurfacePoint>& controls,
                         const SurfacePoint& point) {
    if (!controls.empty() &&
        DistanceSq(controls.back().world, point.world) <=
            kMinSegmentLength * kMinSegmentLength) {
        controls.back() = point;
        return;
    }
    controls.push_back(point);
}

void BuildRenderSplitControls(const Segment& original,
                              const SurfacePoint& splitPoint,
                              size_t splitIndex,
                              std::vector<SurfacePoint>& left,
                              std::vector<SurfacePoint>& right) {
    left.clear();
    right.clear();
    if (original.renderPoints.size() < 2u)
        return;

    left.reserve(splitIndex + 2u);
    for (size_t i = 0; i <= splitIndex; ++i)
        PushDistinctControl(left, SampleRenderPointSurfacePoint(original, i));
    PushDistinctControl(left, splitPoint);

    right.reserve(original.renderPoints.size() - splitIndex);
    PushDistinctControl(right, splitPoint);
    for (size_t i = splitIndex + 1u; i < original.renderPoints.size(); ++i)
        PushDistinctControl(right, SampleRenderPointSurfacePoint(original, i));

    if (!original.controls.empty()) {
        if (!left.empty())
            left.front() = original.controls.front();
        if (!right.empty())
            right.back() = original.controls.back();
    }
    if (!left.empty())
        left.back() = splitPoint;
    if (!right.empty())
        right.front() = splitPoint;
}

void AppendBoundarySegmentControls(const Segment& segment,
                                   bool forward,
                                   std::vector<SurfacePoint>& controls) {
    const auto appendPoint = [&](const SurfacePoint& point) {
        if (controls.empty() ||
            !SurfacePointNear(controls.back(), point, 1.0e-5f)) {
            controls.push_back(point);
        }
    };

    if (forward) {
        for (const SurfacePoint& point : segment.controls)
            appendPoint(point);
    } else {
        for (auto it = segment.controls.rbegin();
             it != segment.controls.rend();
             ++it) {
            appendPoint(*it);
        }
    }
}

bool SnapshotSurfacePointEquals(const SurfacePoint& a, const SurfacePoint& b) {
    return a.world == b.world &&
           a.boundaryVertex.value == b.boundaryVertex.value &&
           a.boundaryEdge.value == b.boundaryEdge.value &&
           a.boundaryEdgeT == b.boundaryEdgeT;
}

bool SnapshotAnchorEquals(const Anchor& a, const Anchor& b) {
    return a.id == b.id &&
           SnapshotSurfacePointEquals(a.point, b.point) &&
           a.corner == b.corner &&
           a.intersection == b.intersection &&
           a.snapped == b.snapped &&
           a.boundary == b.boundary &&
           a.boundaryVertex.value == b.boundaryVertex.value &&
           a.boundaryEdge.value == b.boundaryEdge.value &&
           a.boundaryEdgeT == b.boundaryEdgeT;
}

bool SnapshotSegmentEquals(const Segment& a, const Segment& b) {
    if (a.id != b.id ||
        a.anchorA != b.anchorA ||
        a.anchorB != b.anchorB ||
        a.closed != b.closed ||
        a.boundary != b.boundary ||
        a.patchGraph != b.patchGraph ||
        a.loopId != b.loopId ||
        a.divisions != b.divisions ||
        a.hardEdge != b.hardEdge ||
        a.cornerA != b.cornerA ||
        a.cornerB != b.cornerB ||
        a.boundaryEdge.value != b.boundaryEdge.value ||
        a.boundaryT0 != b.boundaryT0 ||
        a.boundaryT1 != b.boundaryT1 ||
        a.controls.size() != b.controls.size()) {
        return false;
    }

    for (size_t i = 0; i < a.controls.size(); ++i) {
        if (!SnapshotSurfacePointEquals(a.controls[i], b.controls[i]))
            return false;
    }
    return true;
}

bool SnapshotFaceEquals(const PatchFace& a, const PatchFace& b) {
    return a.id == b.id &&
           a.anchors == b.anchors &&
           a.segments == b.segments &&
           a.cornerIndices == b.cornerIndices &&
           a.suppressed == b.suppressed &&
           a.patternIndex == b.patternIndex &&
           a.hasPoleTarget == b.hasPoleTarget &&
           a.poleTargetWorld == b.poleTargetWorld;
}

bool SnapshotAnchorSegmentOrderEquals(const AnchorSegmentOrder& a,
                                      const AnchorSegmentOrder& b) {
    return a.anchorId == b.anchorId &&
           a.segmentIds == b.segmentIds;
}

bool SnapshotSuppressedPatchCyclesEqual(
    const std::vector<std::vector<int>>& a,
    const std::vector<std::vector<int>>& b) {
    return a == b;
}

template <typename T, typename Equal>
bool SnapshotVectorEquals(const std::vector<T>& a,
                          const std::vector<T>& b,
                          Equal equal) {
    return a.size() == b.size() &&
           std::equal(a.begin(), a.end(), b.begin(), equal);
}

bool ContainsCycle(const std::vector<std::vector<int>>& cycles,
                   const std::vector<int>& cycle) {
    return std::binary_search(cycles.begin(), cycles.end(), cycle);
}

bool InsertCycle(std::vector<std::vector<int>>& cycles,
                 std::vector<int> cycle) {
    auto found = std::lower_bound(cycles.begin(), cycles.end(), cycle);
    if (found != cycles.end() && *found == cycle)
        return false;
    cycles.insert(found, std::move(cycle));
    return true;
}

bool EraseCycle(std::vector<std::vector<int>>& cycles,
                const std::vector<int>& cycle) {
    auto found = std::lower_bound(cycles.begin(), cycles.end(), cycle);
    if (found == cycles.end() || *found != cycle)
        return false;
    cycles.erase(found);
    return true;
}

} // namespace

RetopoGuideModel::RetopoGuideModel(const RetopoSettings& settings)
    : settings_(settings) {}

MeshingGuideView RetopoGuideModel::GetMeshingView() const {
    return {anchors_, segments_, faces_};
}

void RetopoGuideModel::Clear() {
    anchors_.clear();
    segments_.clear();
    faces_.clear();
    anchorSegmentOrders_.clear();
    suppressedPatchAnchorCycles_.clear();
    cappedLoopIds_.clear();
    nextAnchorId_ = 1;
    nextSegmentId_ = 1;
    nextFaceId_ = 1;
}

bool RetopoGuideModel::HasUserCurves() const {
    return std::any_of(segments_.begin(),
                       segments_.end(),
                       [](const Segment& segment) {
                           return segment.patchGraph;
                       });
}

void RetopoGuideModel::ClearUserGuides() {
    segments_.erase(
        std::remove_if(segments_.begin(),
                       segments_.end(),
                       [](const Segment& segment) {
                           return segment.patchGraph;
                       }),
        segments_.end());
    anchors_.erase(
        std::remove_if(anchors_.begin(),
                       anchors_.end(),
                       [&](const Anchor& anchor) {
                           if (anchor.boundary)
                               return false;
                           return !AnchorParticipatesInPatchGraph(anchor.id);
                       }),
        anchors_.end());
    suppressedPatchAnchorCycles_.clear();
    cappedLoopIds_.clear();
    anchorSegmentOrders_.clear();
    RebuildTopologyFaces();
}

void RetopoGuideModel::ClearBoundaryConstraints() {
    ClearBoundaryConstraints(true);
}

void RetopoGuideModel::ClearBoundaryConstraints(bool rebuildFaces) {
    segments_.erase(
        std::remove_if(segments_.begin(),
                       segments_.end(),
                       [](const Segment& segment) {
                           return segment.boundary;
                       }),
        segments_.end());
    anchors_.erase(
        std::remove_if(anchors_.begin(),
                       anchors_.end(),
                       [](const Anchor& anchor) {
                           return anchor.boundary;
                       }),
        anchors_.end());
    if (rebuildFaces)
        RebuildTopologyFaces();
}

void RetopoGuideModel::SetBoundaryConstraints(
    const std::vector<BoundaryConstraint>& constraints) {
    if (constraints.empty()) {
        ClearBoundaryConstraints(false);
        RebuildTopologyFaces();
        return;
    }

    segments_.erase(
        std::remove_if(segments_.begin(),
                       segments_.end(),
                       [](const Segment& segment) {
                           return segment.boundary && !segment.patchGraph;
                       }),
        segments_.end());

    std::unordered_map<uint32_t, int> anchorByVertex;
    anchorByVertex.reserve(constraints.size() * 2u);
    for (const Anchor& anchor : anchors_) {
        if (anchor.boundary && anchor.boundaryVertex.IsValid())
            anchorByVertex.try_emplace(anchor.boundaryVertex.value, anchor.id);
    }

    std::unordered_set<int> activeBoundaryAnchors;
    activeBoundaryAnchors.reserve(constraints.size() * 2u);

    auto boundaryAnchor = [&](const SurfacePoint& point,
                              VertexId vertex,
                              EdgeId edge,
                              float edgeT) {
        if (vertex.IsValid()) {
            const auto found = anchorByVertex.find(vertex.value);
            if (found != anchorByVertex.end()) {
                if (Anchor* anchor = FindAnchor(found->second)) {
                    anchor->point = point;
                    anchor->point.boundaryVertex = vertex;
                    anchor->corner = true;
                    anchor->intersection = false;
                    anchor->snapped = true;
                    anchor->boundary = true;
                    anchor->boundaryVertex = vertex;
                    anchor->boundaryEdge = edge;
                    anchor->boundaryEdgeT = edgeT;
                    FillMissingSurfaceFrame(anchor->point, point);
                    activeBoundaryAnchors.insert(found->second);
                    return found->second;
                }
                anchorByVertex.erase(found);
            }
        }

        Anchor anchor;
        anchor.id = nextAnchorId_++;
        anchor.point = point;
        anchor.point.boundaryVertex = vertex;
        anchor.corner = true;
        anchor.intersection = false;
        anchor.snapped = true;
        anchor.boundary = true;
        anchor.boundaryVertex = vertex;
        anchor.boundaryEdge = edge;
        anchor.boundaryEdgeT = edgeT;
        anchors_.push_back(std::move(anchor));
        const int id = anchors_.back().id;
        if (vertex.IsValid())
            anchorByVertex[vertex.value] = id;
        activeBoundaryAnchors.insert(id);
        return id;
    };

    for (const BoundaryConstraint& constraint : constraints) {
        const int anchorA =
            boundaryAnchor(constraint.a,
                           constraint.vertexA,
                           constraint.edge,
                           constraint.a.boundaryEdgeT);
        const int anchorB =
            boundaryAnchor(constraint.b,
                           constraint.vertexB,
                           constraint.edge,
                           constraint.b.boundaryEdgeT);
        if (anchorA < 0 || anchorB < 0 || anchorA == anchorB)
            continue;

        Segment segment;
        segment.id = nextSegmentId_++;
        segment.anchorA = anchorA;
        segment.anchorB = anchorB;
        segment.boundary = true;
        segment.patchGraph = false;
        segment.boundaryEdge = constraint.edge;
        segment.boundaryT0 = 0.0f;
        segment.boundaryT1 = 1.0f;
        segment.controls = {constraint.a, constraint.b};
        RebuildSegment(segment);
        if (segment.renderPoints.size() >= 2u)
            segments_.push_back(std::move(segment));
    }

    for (Segment& segment : segments_) {
        if (!segment.boundary || !segment.patchGraph)
            continue;

        bool preservedEdgeSet = !segment.controls.empty();
        for (SurfacePoint& control : segment.controls) {
            if (!control.boundaryVertex.IsValid()) {
                preservedEdgeSet = false;
                break;
            }
            const auto found = anchorByVertex.find(control.boundaryVertex.value);
            if (found == anchorByVertex.end()) {
                preservedEdgeSet = false;
                break;
            }
            const Anchor* anchor = FindAnchor(found->second);
            if (!anchor || !anchor->boundary) {
                preservedEdgeSet = false;
                break;
            }
            control = anchor->point;
        }

        if (!preservedEdgeSet ||
            segment.controls.size() < 2u ||
            !ControlsHaveExtentFromStart(
                segment.controls,
                kMinSegmentLength)) {
            std::vector<SurfacePoint> controls;
            if (BuildBoundaryPathControls(segment.anchorA,
                                          segment.anchorB,
                                          controls)) {
                segment.controls = std::move(controls);
            }
        }

        RebuildSegment(segment);
    }

    anchors_.erase(
        std::remove_if(anchors_.begin(),
                       anchors_.end(),
                       [&](const Anchor& anchor) {
                           return anchor.boundary &&
                                  activeBoundaryAnchors.find(anchor.id) ==
                                      activeBoundaryAnchors.end() &&
                                  !AnchorParticipatesInPatchGraph(anchor.id);
                       }),
        anchors_.end());
    RebuildTopologyFaces();
}

Snapshot RetopoGuideModel::CaptureSnapshot() const {
    Snapshot snapshot;
    snapshot.anchors = anchors_;
    snapshot.segments = segments_;
    snapshot.faces = faces_;
    snapshot.anchorSegmentOrders = anchorSegmentOrders_;
    snapshot.suppressedPatchAnchorCycles = suppressedPatchAnchorCycles_;
    snapshot.cappedLoopIds = cappedLoopIds_;
    snapshot.nextAnchorId = nextAnchorId_;
    snapshot.nextSegmentId = nextSegmentId_;
    snapshot.nextFaceId = nextFaceId_;
    return snapshot;
}

void RetopoGuideModel::RestoreSnapshot(const Snapshot& snapshot) {
    anchors_ = snapshot.anchors;
    segments_ = snapshot.segments;
    faces_ = snapshot.faces;
    anchorSegmentOrders_ = snapshot.anchorSegmentOrders;
    suppressedPatchAnchorCycles_ = snapshot.suppressedPatchAnchorCycles;
    cappedLoopIds_ = snapshot.cappedLoopIds;

    for (const PatchFace& face : faces_)
        RememberSuppressedPatch(face);
    ApplySuppressedPatchStates(faces_);
    nextAnchorId_ = snapshot.nextAnchorId;
    nextSegmentId_ = snapshot.nextSegmentId;
    nextFaceId_ = snapshot.nextFaceId;
}

bool RetopoGuideModel::SnapshotEquals(const Snapshot& a,
                                      const Snapshot& b) const {
    return a.nextAnchorId == b.nextAnchorId &&
           a.nextSegmentId == b.nextSegmentId &&
           a.nextFaceId == b.nextFaceId &&
           SnapshotVectorEquals(a.anchors, b.anchors, SnapshotAnchorEquals) &&
           SnapshotVectorEquals(a.segments, b.segments, SnapshotSegmentEquals) &&
           SnapshotVectorEquals(a.faces, b.faces, SnapshotFaceEquals) &&
           SnapshotVectorEquals(a.anchorSegmentOrders,
                                b.anchorSegmentOrders,
                                SnapshotAnchorSegmentOrderEquals) &&
           SnapshotSuppressedPatchCyclesEqual(a.suppressedPatchAnchorCycles,
                                              b.suppressedPatchAnchorCycles) &&
           a.cappedLoopIds == b.cappedLoopIds;
}

Anchor* RetopoGuideModel::FindAnchor(int id) {
    return clay::retopo::FindAnchor(std::span<Anchor>(anchors_), id);
}

const Anchor* RetopoGuideModel::FindAnchor(int id) const {
    return clay::retopo::FindAnchor(std::span<const Anchor>(anchors_), id);
}

Segment* RetopoGuideModel::FindSegment(int id) {
    return clay::retopo::FindSegment(std::span<Segment>(segments_), id);
}

const Segment* RetopoGuideModel::FindSegment(int id) const {
    return clay::retopo::FindSegment(std::span<const Segment>(segments_), id);
}

PatchFace* RetopoGuideModel::FindFace(int id) {
    const auto found =
        std::find_if(faces_.begin(), faces_.end(), [id](const PatchFace& face) {
            return face.id == id;
        });
    return found != faces_.end() ? &*found : nullptr;
}

const PatchFace* RetopoGuideModel::FindFace(int id) const {
    const auto found =
        std::find_if(faces_.begin(), faces_.end(), [id](const PatchFace& face) {
            return face.id == id;
        });
    return found != faces_.end() ? &*found : nullptr;
}

bool RetopoGuideModel::SetPatchSuppressed(int faceId, bool suppressed) {
    PatchFace* face = FindFace(faceId);
    if (!face)
        return false;
    return SetPatchSuppressedByAnchorCycle(face->anchors, suppressed);
}

bool RetopoGuideModel::SetPatchSuppressedByAnchorCycle(
    const std::vector<int>& anchors,
    bool suppressed) {
    const std::vector<int> key = CanonicalRetopoCycle(anchors);
    if (key.empty())
        return false;

    bool changed = suppressed
        ? InsertCycle(suppressedPatchAnchorCycles_, key)
        : EraseCycle(suppressedPatchAnchorCycles_, key);

    for (PatchFace& face : faces_) {
        if (CanonicalRetopoCycle(face.anchors) != key)
            continue;
        if (face.suppressed != suppressed) {
            face.suppressed = suppressed;
            changed = true;
        }
    }
    return changed;
}

void RetopoGuideModel::ApplySuppressedPatchStates(
    std::vector<PatchFace>& faces) const {
    for (PatchFace& face : faces) {
        if (ContainsCycle(suppressedPatchAnchorCycles_,
                          CanonicalRetopoCycle(face.anchors))) {
            face.suppressed = true;
        }
    }
}

void RetopoGuideModel::ApplyPatchOverrides(
    std::vector<PatchFace>& faces) const {
    ApplySuppressedPatchStates(faces);
    for (PatchFace& target : faces) {
        const std::vector<int> key = CanonicalRetopoCycle(target.anchors);
        for (const PatchFace& authored : faces_) {
            if (CanonicalRetopoCycle(authored.anchors) != key)
                continue;
            target.patternIndex = authored.patternIndex;
            target.hasPoleTarget = authored.hasPoleTarget;
            target.poleTargetWorld = authored.poleTargetWorld;
            break;
        }
    }
}

bool RetopoGuideModel::SetPatchPoleTarget(int faceId,
                                          std::optional<Vec3> targetWorld) {
    PatchFace* face = FindFace(faceId);
    if (!face)
        return false;
    return SetPatchPoleTargetByAnchorCycle(face->anchors, targetWorld);
}

bool RetopoGuideModel::SetPatchPoleTargetByAnchorCycle(
    const std::vector<int>& anchors,
    std::optional<Vec3> targetWorld) {
    const std::vector<int> key = CanonicalRetopoCycle(anchors);
    if (key.empty())
        return false;
    bool changed = false;
    for (PatchFace& face : faces_) {
        if (CanonicalRetopoCycle(face.anchors) != key)
            continue;
        if (targetWorld) {
            if (!face.hasPoleTarget ||
                DistanceSq(face.poleTargetWorld, *targetWorld) > 1.0e-12f) {
                face.hasPoleTarget = true;
                face.poleTargetWorld = *targetWorld;
                changed = true;
            }
        } else if (face.hasPoleTarget) {
            face.hasPoleTarget = false;
            face.poleTargetWorld = {0.0f, 0.0f, 0.0f};
            changed = true;
        }
    }
    return changed;
}

bool RetopoGuideModel::CyclePatchPattern(int faceId, int delta) {
    PatchFace* face = FindFace(faceId);
    if (!face)
        return false;
    return CyclePatchPatternByAnchorCycle(face->anchors, delta);
}

bool RetopoGuideModel::CyclePatchPatternByAnchorCycle(
    const std::vector<int>& anchors,
    int delta) {
    const std::vector<int> key = CanonicalRetopoCycle(anchors);
    if (key.empty() || delta == 0)
        return false;
    bool changed = false;
    for (PatchFace& face : faces_) {
        if (CanonicalRetopoCycle(face.anchors) != key)
            continue;
        int nextIndex = face.patternIndex + delta;
        if (nextIndex < 0)
            nextIndex = 0;
        if (nextIndex > 1024)
            nextIndex = 0;
        if (nextIndex != face.patternIndex) {
            face.patternIndex = nextIndex;
            changed = true;
        }
    }
    return changed;
}

int RetopoGuideModel::ToggleAnchorCornerState(int anchorId) {
    std::vector<Segment*> incident;
    for (Segment& segment : segments_) {
        if (!segment.patchGraph || segment.boundary)
            continue;
        if (segment.anchorA == anchorId || segment.anchorB == anchorId)
            incident.push_back(&segment);
    }
    if (incident.empty())
        return -2;

    int current = -1;
    for (const Segment* segment : incident) {
        if (segment->anchorA == anchorId && segment->cornerA != -1) {
            current = segment->cornerA;
            break;
        }
        if (segment->anchorB == anchorId && segment->cornerB != -1) {
            current = segment->cornerB;
            break;
        }
    }
    const int nextState = current == -1 ? 0 : (current == 0 ? 1 : -1);
    for (Segment* segment : incident) {
        if (segment->anchorA == anchorId)
            segment->cornerA = nextState;
        if (segment->anchorB == anchorId)
            segment->cornerB = nextState;
    }
    RebuildTopologyFaces();
    return nextState;
}

bool RetopoGuideModel::IsLoopCapped(int loopId) const {
    return loopId > 0 &&
           std::find(cappedLoopIds_.begin(), cappedLoopIds_.end(), loopId) !=
               cappedLoopIds_.end();
}

bool RetopoGuideModel::ToggleLoopCap(int loopId) {
    if (loopId <= 0)
        return false;
    const auto found =
        std::find(cappedLoopIds_.begin(), cappedLoopIds_.end(), loopId);
    if (found != cappedLoopIds_.end()) {
        cappedLoopIds_.erase(found);
    } else {
        cappedLoopIds_.push_back(loopId);
        std::sort(cappedLoopIds_.begin(), cappedLoopIds_.end());
    }
    return true;
}

std::vector<int> RetopoGuideModel::SegmentIdsForLoop(int loopId) const {
    std::vector<int> ids;
    if (loopId <= 0)
        return ids;
    for (const Segment& segment : segments_) {
        if (!segment.patchGraph || segment.boundary)
            continue;
        const int effectiveLoopId =
            segment.loopId > 0 ? segment.loopId : (segment.closed ? segment.id : 0);
        if (effectiveLoopId == loopId)
            ids.push_back(segment.id);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

void RetopoGuideModel::RememberSuppressedPatch(const PatchFace& face) {
    if (face.suppressed)
        InsertCycle(suppressedPatchAnchorCycles_,
                    CanonicalRetopoCycle(face.anchors));
}

bool RetopoGuideModel::AnchorParticipatesInPatchGraph(int anchorId) const {
    return std::any_of(segments_.begin(),
                       segments_.end(),
                       [anchorId](const Segment& segment) {
                           return segment.patchGraph &&
                                  (segment.anchorA == anchorId ||
                                   segment.anchorB == anchorId);
                       });
}

int RetopoGuideModel::CreateAnchor(const SurfacePoint& point,
                                   bool corner,
                                   bool intersection,
                                   bool snapped) {
    for (Anchor& anchor : anchors_) {
        if (anchor.boundary && !AnchorParticipatesInPatchGraph(anchor.id))
            continue;
        if (SameSurfaceLocation(anchor.point, point)) {
            anchor.corner = anchor.corner || corner;
            anchor.intersection = anchor.intersection || intersection;
            anchor.snapped = anchor.snapped || snapped;
            FillMissingSurfaceFrame(anchor.point, point);
            return anchor.id;
        }
    }

    Anchor anchor;
    anchor.id = nextAnchorId_++;
    anchor.point = point;
    anchor.corner = corner;
    anchor.intersection = intersection;
    anchor.snapped = snapped;
    anchor.boundary = false;
    anchors_.push_back(std::move(anchor));
    return anchors_.back().id;
}

int RetopoGuideModel::EnsureAnchorForSample(const StrokeSample& sample,
                                            bool corner,
                                            bool intersection) {
    if (sample.snapAnchor >= 0 && FindAnchor(sample.snapAnchor))
        return sample.snapAnchor;
    if (sample.snapSegment >= 0) {
        return SplitSegmentAtPoint(sample.snapSegment,
                                   sample.point,
                                   sample.snapSegmentT,
                                   intersection);
    }
    return CreateAnchor(
        sample.point,
        corner,
        intersection,
        sample.snapAnchor >= 0 || sample.snapSegment >= 0 ||
            sample.symmetryLine);
}

int RetopoGuideModel::SplitSegmentAtPoint(int segmentId,
                                          const SurfacePoint& point,
                                          float segmentT,
                                          bool intersection) {
    Segment* segment = FindSegment(segmentId);
    if (!segment || segment->anchorA < 0 || segment->anchorB < 0)
        return -1;

    const Anchor* a = FindAnchor(segment->anchorA);
    const Anchor* b = FindAnchor(segment->anchorB);
    if (a && (segmentT <= 0.0f || SameSurfaceLocation(a->point, point)))
        return a->id;
    if (b && (segmentT >= 1.0f || SameSurfaceLocation(b->point, point)))
        return b->id;

    std::string divisionError;
    float lengthFraction = RetopoClamp01(segmentT);
    if (!segment->boundary && segment->renderPoints.size() >= 2) {
        const auto [index, t] = SegmentRenderSplitByParameter(segment->renderPoints, segmentT);
        float before = 0, total = 0;
        for (size_t i = 1; i < segment->renderPoints.size(); ++i) {
            const float length = Distance(segment->renderPoints[i], segment->renderPoints[i - 1]);
            total += length;
            if (i <= index) before += length;
            else if (i == index + 1) before += length * RetopoClamp01(t);
        }
        if (total > 0) lengthFraction = before / total;
    }
    const std::array<float, 2> divisionLengths{lengthFraction, 1.0f - lengthFraction};
    const auto splitDivisions = PartitionRetopoDivisions(segment->divisions, divisionLengths, divisionError);
    if (!divisionError.empty()) return -1;
    int anchorId = -1;
    bool reusedAnchor = false;
    SurfacePoint targetPoint = WithSurfaceFrameFromSegment(
        point,
        *segment,
        segmentT);
    for (Anchor& anchor : anchors_) {
        if (!SameSurfaceLocation(anchor.point, targetPoint))
            continue;
        anchor.corner = true;
        anchor.intersection = anchor.intersection || intersection;
        anchor.snapped = true;
        FillMissingSurfaceFrame(anchor.point, targetPoint);
        anchorId = anchor.id;
        reusedAnchor = true;
        targetPoint = anchor.point;
        break;
    }
    if (anchorId < 0)
        anchorId = CreateAnchor(targetPoint, true, intersection, true);
    if (Anchor* anchor = FindAnchor(anchorId);
        anchor && segment->boundary) {
        anchor->boundary = true;
        anchor->boundaryVertex = {};
        anchor->boundaryEdge = targetPoint.boundaryEdge.IsValid()
            ? targetPoint.boundaryEdge
            : segment->boundaryEdge;
        anchor->boundaryEdgeT = targetPoint.boundaryEdge.IsValid()
            ? targetPoint.boundaryEdgeT
            : segment->boundaryT0 +
                  (segment->boundaryT1 - segment->boundaryT0) *
                      RetopoClamp01(segmentT);
    }

    Segment original = *segment;
    if (original.closed && original.loopId == 0) original.loopId = original.id;
    if (original.controls.size() < 2u) {
        original.controls.clear();
        if (a)
            original.controls.push_back(a->point);
        original.controls.push_back(targetPoint);
        if (b)
            original.controls.push_back(b->point);
    }

    SurfacePoint splitPoint = targetPoint;
    std::vector<SurfacePoint> left;
    std::vector<SurfacePoint> right;
    std::vector<Vec3> leftRender;
    std::vector<Vec3> rightRender;
    if (!original.boundary && original.renderPoints.size() >= 2u) {
        const std::pair<size_t, float> split =
            SegmentRenderSplitByParameter(original.renderPoints, segmentT);
        const size_t splitIndex =
            std::min(original.renderPoints.size() - 2u, split.first);
        const float localT = RetopoClamp01(split.second);
        if (splitIndex + 1u < original.renderPoints.size()) {
            splitPoint.world =
                Lerp(original.renderPoints[splitIndex],
                           original.renderPoints[splitIndex + 1u],
                           localT);
            splitPoint.normal = targetPoint.normal;
            splitPoint.hasNormal = targetPoint.hasNormal;
            splitPoint.objectId = targetPoint.objectId;
            splitPoint.faceId = targetPoint.faceId;
            splitPoint.boundaryEdge = targetPoint.boundaryEdge;
            splitPoint.boundaryEdgeT = targetPoint.boundaryEdgeT;
        }
        BuildRenderSplitControls(original, splitPoint, splitIndex, left, right);
        leftRender.assign(original.renderPoints.begin(), original.renderPoints.begin() + splitIndex + 1u);
        if (DistanceSq(leftRender.back(), splitPoint.world) > 0.0f)
            leftRender.push_back(splitPoint.world);
        rightRender.push_back(splitPoint.world);
        for (size_t i = splitIndex + 1u; i < original.renderPoints.size(); ++i)
            if (DistanceSq(rightRender.back(), original.renderPoints[i]) > 0.0f)
                rightRender.push_back(original.renderPoints[i]);
    } else {
        const size_t count = original.controls.size();
        const std::pair<size_t, float> split =
            SegmentControlSplitByLength(original.controls, segmentT);
        const size_t splitIndex = std::min(count - 2u, split.first);
        const float localT = RetopoClamp01(split.second);

        if (splitIndex + 1u < count) {
            splitPoint =
                LerpSurfacePoint(original.controls[splitIndex],
                                 original.controls[splitIndex + 1u],
                                 localT);
            splitPoint.world = targetPoint.world;
            splitPoint.normal = targetPoint.normal;
            splitPoint.hasNormal = targetPoint.hasNormal;
            splitPoint.objectId = targetPoint.objectId;
            splitPoint.faceId = targetPoint.faceId;
            splitPoint.boundaryEdge = targetPoint.boundaryEdge;
            splitPoint.boundaryEdgeT = targetPoint.boundaryEdgeT;
        }

        left.reserve(splitIndex + 2u);
        right.reserve(count - splitIndex);
        for (size_t i = 0; i <= splitIndex; ++i)
            left.push_back(original.controls[i]);
        left.push_back(splitPoint);
        right.push_back(splitPoint);
        for (size_t i = splitIndex + 1u; i < count; ++i)
            right.push_back(original.controls[i]);
    }

    if (!reusedAnchor) {
        if (Anchor* anchor = FindAnchor(anchorId)) {
            anchor->point = splitPoint;
            anchor->snapped = true;
            if (anchor->boundary) {
                anchor->point.boundaryEdge = anchor->boundaryEdge;
                anchor->point.boundaryEdgeT = anchor->boundaryEdgeT;
                anchor->point.boundaryVertex = anchor->boundaryVertex;
            }
        }
    }

    segment->anchorB = anchorId;
    segment->divisions = splitDivisions[0];
    segment->hardEdge = original.hardEdge;
    segment->loopId = original.loopId;
    segment->closed = false;
    segment->cornerB = -1;
    segment->controls = std::move(left);
    segment->boundary = original.boundary;
    segment->patchGraph = original.patchGraph;
    segment->boundaryEdge = original.boundaryEdge;
    segment->boundaryT0 = original.boundaryT0;
    segment->boundaryT1 =
        original.boundaryT0 +
        (original.boundaryT1 - original.boundaryT0) *
            RetopoClamp01(segmentT);
    RebuildSegment(*segment);
    if (!leftRender.empty()) segment->renderPoints = std::move(leftRender);

    const int rightId = AddSegment(anchorId,
                                   original.anchorB,
                                   std::move(right),
                                   original.boundary,
                                   original.boundaryEdge,
                                   segment->boundaryT1,
                                   original.boundaryT1,
                                   original.patchGraph);
    if (auto* rightSegment = FindSegment(rightId)) {
        if (!rightRender.empty()) rightSegment->renderPoints = std::move(rightRender);
        rightSegment->loopId = original.loopId;
        rightSegment->divisions = splitDivisions[1];
        rightSegment->hardEdge = original.hardEdge;
        rightSegment->cornerA = -1;
        rightSegment->cornerB = original.cornerB;
    }
    RebuildTopologyFaces();
    return anchorId;
}

int RetopoGuideModel::AddSegment(int anchorA,
                                 int anchorB,
                                 std::vector<SurfacePoint> controls,
                                 bool boundary,
                                 EdgeId boundaryEdge,
                                 float boundaryT0,
                                 float boundaryT1,
                                 bool patchGraph) {
    if (anchorA < 0 || anchorB < 0)
        return -1;

    const bool closed = anchorA == anchorB;
    if (closed && !ClosedControlsAreNondegenerate(controls)) {
        return -1;
    }

    Segment segment;
    segment.id = nextSegmentId_++;
    segment.anchorA = anchorA;
    segment.anchorB = anchorB;
    segment.closed = closed;
    segment.loopId = closed && !boundary ? segment.id : 0;
    segment.boundary = boundary;
    segment.patchGraph = patchGraph;
    segment.boundaryEdge = boundaryEdge;
    segment.boundaryT0 = boundaryT0;
    segment.boundaryT1 = boundaryT1;
    segment.controls = std::move(controls);
    RebuildSegment(segment);
    if (segment.renderPoints.size() < 2u)
        return -1;

    segments_.push_back(std::move(segment));
    RebuildTopologyFaces();
    return segments_.back().id;
}

bool RetopoGuideModel::DeleteAnchorById(int anchorId) {
    const Anchor* deleteAnchor = FindAnchor(anchorId);
    if (!deleteAnchor)
        return false;

    struct IncidentSegment {
        Segment segment;
        bool touchesStart = false;
        bool touchesEnd = false;
    };

    std::vector<IncidentSegment> incident;
    for (const Segment& segment : segments_) {
        if (!segment.patchGraph)
            continue;
        const bool touchesStart = segment.anchorA == anchorId;
        const bool touchesEnd = segment.anchorB == anchorId;
        if (!touchesStart && !touchesEnd)
            continue;
        incident.push_back({segment, touchesStart, touchesEnd});
    }

    if (deleteAnchor->boundary) {
        if (incident.empty())
            return false;
        segments_.erase(
            std::remove_if(segments_.begin(),
                           segments_.end(),
                           [&](const Segment& segment) {
                               return segment.patchGraph &&
                                      (segment.anchorA == anchorId ||
                                       segment.anchorB == anchorId);
                           }),
            segments_.end());
        RemoveInvalidSegments();
        RebuildTopologyFaces();
        return true;
    }

    auto eraseAnchor = [&]() {
        anchors_.erase(
            std::remove_if(anchors_.begin(),
                           anchors_.end(),
                           [anchorId](const Anchor& anchor) {
                               return anchor.id == anchorId;
                           }),
            anchors_.end());
    };

    if (incident.empty()) {
        eraseAnchor();
        RebuildTopologyFaces();
        return true;
    }

    auto eraseIncidentSegments = [&]() {
        segments_.erase(
            std::remove_if(segments_.begin(),
                           segments_.end(),
                           [&](const Segment& segment) {
                               return segment.anchorA == anchorId ||
                                      segment.anchorB == anchorId;
                           }),
            segments_.end());
    };

    auto otherAnchor = [anchorId](const IncidentSegment& incidentSegment) {
        const Segment& segment = incidentSegment.segment;
        return segment.anchorA == anchorId ? segment.anchorB : segment.anchorA;
    };

    auto orientedControls = [&](Segment segment, bool endAtAnchor) {
        EnsureSegmentEndpointControls(segment);
        std::vector<SurfacePoint> controls = segment.controls;
        const bool anchorAtStart = segment.anchorA == anchorId;
        const bool anchorAtEnd = segment.anchorB == anchorId;
        if ((endAtAnchor && anchorAtStart) ||
            (!endAtAnchor && anchorAtEnd)) {
            std::reverse(controls.begin(), controls.end());
        }
        if (controls.empty()) {
            if (const Anchor* anchor = FindAnchor(anchorId))
                controls.push_back(anchor->point);
        }
        if (!anchorAtStart && !anchorAtEnd)
            controls.clear();
        return controls;
    };

    const bool canBridge =
        incident.size() == 2u &&
        !incident[0].segment.closed &&
        !incident[1].segment.closed &&
        (incident[0].touchesStart != incident[0].touchesEnd) &&
        (incident[1].touchesStart != incident[1].touchesEnd);

    if (canBridge) {
        int joinedDivisions = 0;
        if (incident[0].segment.divisions || incident[1].segment.divisions) {
            for (const auto& part : incident)
                joinedDivisions += part.segment.divisions
                    ? part.segment.divisions
                    : std::max(1, int(std::round(PolylineLength(part.segment.renderPoints) /
                                                 std::max(settings_.sampleSpacing, 1e-5f))));
            if (joinedDivisions > 4096) return false;
        }
        const int anchorA = otherAnchor(incident[0]);
        const int anchorB = otherAnchor(incident[1]);
        std::vector<SurfacePoint> controls =
            orientedControls(incident[0].segment, true);
        std::vector<SurfacePoint> right =
            orientedControls(incident[1].segment, false);

        if (!controls.empty() && !right.empty()) {
            controls.reserve(controls.size() + right.size() - 1u);
            controls.insert(controls.end(), right.begin() + 1, right.end());
        }

        eraseIncidentSegments();
        eraseAnchor();
        const int id = AddSegment(anchorA, anchorB, std::move(controls));
        if (auto* joined = FindSegment(id)) {
            joined->divisions = joinedDivisions;
            joined->hardEdge = incident[0].segment.hardEdge && incident[1].segment.hardEdge;
            if (incident[0].segment.loopId == incident[1].segment.loopId) joined->loopId = incident[0].segment.loopId;
            joined->cornerA = incident[0].segment.anchorA == anchorA ? incident[0].segment.cornerA : incident[0].segment.cornerB;
            joined->cornerB = incident[1].segment.anchorB == anchorB ? incident[1].segment.cornerB : incident[1].segment.cornerA;
        }
    } else {
        eraseIncidentSegments();
        eraseAnchor();
    }

    RemoveInvalidSegments();
    const float dupTolSq = std::max(settings_.sampleSpacing * 0.05f, kMinSegmentLength) *
                           std::max(settings_.sampleSpacing * 0.05f, kMinSegmentLength);
    for (size_t i = 0; i < segments_.size(); ++i) {
        if (segments_[i].closed)
            continue;
        const int a0 = std::min(segments_[i].anchorA, segments_[i].anchorB);
        const int b0 = std::max(segments_[i].anchorA, segments_[i].anchorB);
        const Vec3 mid0 = !segments_[i].renderPoints.empty()
                              ? SamplePolylinePoint(segments_[i].renderPoints, 0.5f)
                              : segments_[i].controls[segments_[i].controls.size() / 2u].world;
        for (size_t j = i + 1u; j < segments_.size();) {
            const int a1 = std::min(segments_[j].anchorA, segments_[j].anchorB);
            const int b1 = std::max(segments_[j].anchorA, segments_[j].anchorB);
            const Vec3 mid1 = !segments_[j].renderPoints.empty()
                                  ? SamplePolylinePoint(segments_[j].renderPoints, 0.5f)
                                  : segments_[j].controls[segments_[j].controls.size() / 2u].world;
            if (!segments_[j].closed && a0 == a1 && b0 == b1 &&
                DistanceSq(mid0, mid1) <= dupTolSq) {
                if (segments_[j].boundary && !segments_[i].boundary)
                    std::swap(segments_[i], segments_[j]);
                segments_.erase(segments_.begin() + static_cast<ptrdiff_t>(j));
            } else {
                ++j;
            }
        }
    }
    RemoveOrphanAnchors();
    RebuildTopologyFaces();
    return true;
}

bool RetopoGuideModel::DeleteSegmentById(int segmentId) {
    const Segment* deleteSegment = FindSegment(segmentId);
    if (!deleteSegment || !deleteSegment->patchGraph)
        return false;
    const size_t oldSegmentCount = segments_.size();
    segments_.erase(
        std::remove_if(segments_.begin(),
                       segments_.end(),
                       [segmentId](const Segment& segment) {
                           return segment.id == segmentId;
                       }),
        segments_.end());
    if (segments_.size() == oldSegmentCount)
        return false;

    RemoveOrphanAnchors();
    RebuildTopologyFaces();
    return true;
}

void RetopoGuideModel::MergeAnchorIntoAnchor(int sourceAnchorId,
                                             int targetAnchorId) {
    if (sourceAnchorId < 0 || targetAnchorId < 0 ||
        sourceAnchorId == targetAnchorId) {
        return;
    }

    Anchor* source = FindAnchor(sourceAnchorId);
    Anchor* target = FindAnchor(targetAnchorId);
    if (!source || !target)
        return;

    target->corner = target->corner || source->corner;
    target->intersection = target->intersection || source->intersection;
    target->snapped = true;
    target->point = source->point;
    if (target->boundary || source->boundary) {
        target->boundary = target->boundary || source->boundary;
        if (!target->boundaryVertex.IsValid())
            target->boundaryVertex = source->boundaryVertex;
        if (!target->boundaryEdge.IsValid())
            target->boundaryEdge = source->boundaryEdge;
        target->boundaryEdgeT = source->boundary
            ? source->boundaryEdgeT
            : target->boundaryEdgeT;
    }

    for (Segment& segment : segments_) {
        if (segment.anchorA == sourceAnchorId)
            segment.anchorA = targetAnchorId;
        if (segment.anchorB == sourceAnchorId)
            segment.anchorB = targetAnchorId;
    }

    anchors_.erase(
        std::remove_if(anchors_.begin(),
                       anchors_.end(),
                       [sourceAnchorId](const Anchor& anchor) {
                           return anchor.id == sourceAnchorId;
                       }),
        anchors_.end());

    RemoveInvalidSegments();
    const float dupTolSq = std::max(settings_.sampleSpacing * 0.05f, kMinSegmentLength) *
                           std::max(settings_.sampleSpacing * 0.05f, kMinSegmentLength);
    for (size_t i = 0; i < segments_.size(); ++i) {
        if (segments_[i].closed)
            continue;
        const int a0 = std::min(segments_[i].anchorA, segments_[i].anchorB);
        const int b0 = std::max(segments_[i].anchorA, segments_[i].anchorB);
        const Vec3 mid0 = !segments_[i].renderPoints.empty()
                              ? SamplePolylinePoint(segments_[i].renderPoints, 0.5f)
                              : segments_[i].controls[segments_[i].controls.size() / 2u].world;
        for (size_t j = i + 1u; j < segments_.size();) {
            const int a1 = std::min(segments_[j].anchorA, segments_[j].anchorB);
            const int b1 = std::max(segments_[j].anchorA, segments_[j].anchorB);
            const Vec3 mid1 = !segments_[j].renderPoints.empty()
                                  ? SamplePolylinePoint(segments_[j].renderPoints, 0.5f)
                                  : segments_[j].controls[segments_[j].controls.size() / 2u].world;
            if (!segments_[j].closed && a0 == a1 && b0 == b1 &&
                DistanceSq(mid0, mid1) <= dupTolSq) {
                if (segments_[j].boundary && !segments_[i].boundary)
                    std::swap(segments_[i], segments_[j]);
                segments_.erase(segments_.begin() + static_cast<ptrdiff_t>(j));
            } else {
                ++j;
            }
        }
    }
    RemoveOrphanAnchors();
    RebuildTopologyFaces();
}

void RetopoGuideModel::RemoveInvalidSegments() {
    segments_.erase(
        std::remove_if(segments_.begin(),
                       segments_.end(),
                       [&](const Segment& segment) {
                           if (segment.anchorA < 0 || segment.anchorB < 0 ||
                               !FindAnchor(segment.anchorA) ||
                               !FindAnchor(segment.anchorB)) {
                               return true;
                           }
                           if (segment.anchorA == segment.anchorB) {
                               return !segment.closed ||
                                      !ClosedControlsAreNondegenerate(segment.controls);
                           }
                           return false;
                       }),
        segments_.end());

    for (Segment& segment : segments_)
        RebuildSegment(segment);
}

void RetopoGuideModel::RemoveOrphanAnchors() {
    anchors_.erase(
        std::remove_if(anchors_.begin(),
                       anchors_.end(),
                       [&](const Anchor& anchor) {
                           if (anchor.boundary)
                               return false;
                           return std::none_of(
                               segments_.begin(),
                               segments_.end(),
                               [&](const Segment& segment) {
                                   return segment.anchorA == anchor.id ||
                                          segment.anchorB == anchor.id;
                               });
                       }),
        anchors_.end());
}

void RetopoGuideModel::PopLastSegment() {
    auto found = std::find_if(segments_.rbegin(),
                              segments_.rend(),
                              [](const Segment& segment) {
                                  return segment.patchGraph;
                              });
    if (found == segments_.rend())
        return;
    segments_.erase(std::next(found).base());
    RemoveOrphanAnchors();
    RebuildTopologyFaces();
}

void RetopoGuideModel::RebuildAllSegments() {
    for (Segment& segment : segments_)
        RebuildSegment(segment);
    RebuildTopologyFaces();
}

void RetopoGuideModel::RebuildSegment(Segment& segment) const {
    EnsureSegmentEndpointControls(segment);
    segment.renderPoints =
        RetopoCurveProcessor::BuildSmoothedRenderPoints(
            segment.controls,
            settings_);
}

bool RetopoGuideModel::BuildBoundaryPathControls(
    int anchorA,
    int anchorB,
    std::vector<SurfacePoint>& controls) const {
    const Anchor* a = FindAnchor(anchorA);
    const Anchor* b = FindAnchor(anchorB);
    if (!a || !b || !a->boundary || !b->boundary || anchorA == anchorB)
        return false;

    struct BoundaryAdjacency {
        int from = -1;
        int to = -1;
        const Segment* segment = nullptr;
        bool forward = true;
        float length = 0.0f;
    };
    struct PreviousStep {
        int from = -1;
        const Segment* segment = nullptr;
        bool forward = true;
    };

    std::unordered_map<int, std::vector<BoundaryAdjacency>> graph;
    for (const Segment& segment : segments_) {
        if (!segment.boundary ||
            segment.patchGraph ||
            segment.controls.size() < 2u ||
            segment.anchorA < 0 ||
            segment.anchorB < 0 ||
            segment.anchorA == segment.anchorB) {
            continue;
        }

        const float length = SegmentControlLength(segment);
        graph[segment.anchorA].push_back(
            {segment.anchorA, segment.anchorB, &segment, true, length});
        graph[segment.anchorB].push_back(
            {segment.anchorB, segment.anchorA, &segment, false, length});
    }
    if (graph.find(anchorA) == graph.end() ||
        graph.find(anchorB) == graph.end()) {
        return false;
    }

    using QueueEntry = std::pair<float, int>;
    std::priority_queue<QueueEntry,
                        std::vector<QueueEntry>,
                        std::greater<QueueEntry>>
        queue;
    std::unordered_map<int, float> distance;
    std::unordered_map<int, PreviousStep> previous;

    distance[anchorA] = 0.0f;
    queue.push({0.0f, anchorA});
    while (!queue.empty()) {
        const auto [currentDistance, current] = queue.top();
        queue.pop();
        const auto foundDistance = distance.find(current);
        if (foundDistance == distance.end() ||
            currentDistance > foundDistance->second + 1.0e-6f) {
            continue;
        }
        if (current == anchorB)
            break;

        const auto foundEdges = graph.find(current);
        if (foundEdges == graph.end())
            continue;
        for (const BoundaryAdjacency& edge : foundEdges->second) {
            const float nextDistance = currentDistance + edge.length;
            const auto foundNext = distance.find(edge.to);
            if (foundNext != distance.end() &&
                nextDistance >= foundNext->second - 1.0e-6f) {
                continue;
            }
            distance[edge.to] = nextDistance;
            previous[edge.to] = {current, edge.segment, edge.forward};
            queue.push({nextDistance, edge.to});
        }
    }

    const auto foundTarget = distance.find(anchorB);
    if (foundTarget == distance.end())
        return false;

    std::vector<PreviousStep> path;
    int current = anchorB;
    while (current != anchorA) {
        const auto found = previous.find(current);
        if (found == previous.end() || !found->second.segment)
            return false;
        path.push_back(found->second);
        current = found->second.from;
    }
    std::reverse(path.begin(), path.end());
    if (path.empty())
        return false;

    controls.clear();
    for (const PreviousStep& step : path)
        AppendBoundarySegmentControls(*step.segment, step.forward, controls);
    if (controls.size() < 2u)
        return false;

    controls.front() = a->point;
    controls.back() = b->point;
    return true;
}

bool RetopoGuideModel::BuildBoundaryPathControls(
    const SurfacePoint& a,
    const SurfacePoint& b,
    std::vector<SurfacePoint>& controls) const {
    const auto findBoundaryAnchor = [&](const SurfacePoint& point) {
        const Anchor* best = nullptr;
        float bestDistanceSq = std::numeric_limits<float>::max();
        for (const Anchor& anchor : anchors_) {
            if (!anchor.boundary)
                continue;
            if (point.boundaryVertex.IsValid() &&
                anchor.boundaryVertex == point.boundaryVertex) {
                return &anchor;
            }
            const float distanceSq =
                DistanceSq(anchor.point.world, point.world);
            if (distanceSq < bestDistanceSq) {
                bestDistanceSq = distanceSq;
                best = &anchor;
            }
        }
        if (best && bestDistanceSq <= 1.0e-8f)
            return best;
        return static_cast<const Anchor*>(nullptr);
    };

    const Anchor* anchorA = findBoundaryAnchor(a);
    const Anchor* anchorB = findBoundaryAnchor(b);
    if (!anchorA || !anchorB)
        return false;
    return BuildBoundaryPathControls(anchorA->id,
                                     anchorB->id,
                                     controls);
}

int RetopoGuideModel::PromoteBoundarySpan(int anchorA, int anchorB) {
    if (anchorA < 0 || anchorB < 0 || anchorA == anchorB)
        return -1;
    for (const Segment& segment : segments_) {
        if (!segment.patchGraph || !segment.boundary)
            continue;
        const bool sameDirection =
            segment.anchorA == anchorA && segment.anchorB == anchorB;
        const bool oppositeDirection =
            segment.anchorA == anchorB && segment.anchorB == anchorA;
        if (sameDirection || oppositeDirection)
            return segment.id;
    }

    std::vector<SurfacePoint> controls;
    if (!BuildBoundaryPathControls(anchorA, anchorB, controls)) {
        return -1;
    }

    return AddSegment(anchorA,
                      anchorB,
                      std::move(controls),
                      true,
                      {},
                      0.0f,
                      1.0f,
                      true);
}

void RetopoGuideModel::RebuildTopologyFaces() {
    if (topologyRebuildBatchDepth_ > 0) {
        topologyRebuildPending_ = true;
        return;
    }

    for (const PatchFace& face : faces_)
        RememberSuppressedPatch(face);
    anchorSegmentOrders_ =
        BuildRetopoAnchorSegmentOrders(anchors_,
                                       segments_,
                                       anchorSegmentOrders_);
    faces_ =
        BuildRetopoPatchFaces(anchors_,
                              segments_,
                              anchorSegmentOrders_,
                              faces_,
                              nextFaceId_);
    ApplySuppressedPatchStates(faces_);
}

void RetopoGuideModel::BeginTopologyRebuildBatch() {
    ++topologyRebuildBatchDepth_;
}

void RetopoGuideModel::EndTopologyRebuildBatch() {
    if (topologyRebuildBatchDepth_ <= 0)
        return;
    --topologyRebuildBatchDepth_;
    if (topologyRebuildBatchDepth_ == 0 && topologyRebuildPending_) {
        topologyRebuildPending_ = false;
        RebuildTopologyFaces();
    }
}

void RetopoGuideModel::EnsureSegmentEndpointControls(Segment& segment) const {
    const Anchor* a = FindAnchor(segment.anchorA);
    const Anchor* b = FindAnchor(segment.anchorB);
    if (!a || !b)
        return;

    if (segment.controls.empty()) {
        segment.controls.push_back(a->point);
        segment.controls.push_back(b->point);
    } else if (segment.controls.size() == 1u) {
        segment.controls.front() = a->point;
        segment.controls.push_back(b->point);
    } else {
        segment.controls.front() = a->point;
        segment.controls.back() = b->point;
    }
}

} // namespace clay::retopo
