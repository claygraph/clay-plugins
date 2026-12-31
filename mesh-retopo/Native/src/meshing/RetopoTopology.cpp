#include "meshing/RetopoTopology.h"

#include "tool/RetopoGeometry.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace clay::retopo {

std::vector<int> CanonicalRetopoCycle(const std::vector<int>& cycle) {
    if (cycle.empty())
        return {};

    std::vector<int> best   = cycle;
    auto             rotate = [](const std::vector<int>& value, size_t offset) {
        std::vector<int> result;
        result.reserve(value.size());
        for (size_t i = 0; i < value.size(); ++i)
            result.push_back(value[(i + offset) % value.size()]);
        return result;
    };

    for (size_t offset = 0; offset < cycle.size(); ++offset)
        best = std::min(best, rotate(cycle, offset));
    std::vector<int> reversed = cycle;
    std::reverse(reversed.begin(), reversed.end());
    for (size_t offset = 0; offset < reversed.size(); ++offset)
        best = std::min(best, rotate(reversed, offset));
    return best;
}

namespace {

constexpr float kTopologyEpsilon = 1.0e-5f;

struct ProjectionFrame {
    Vec3 origin{0.0f, 0.0f, 0.0f};
    Vec3 u{1.0f, 0.0f, 0.0f};
    Vec3 v{0.0f, 0.0f, 1.0f};
    Vec3 normal{0.0f, 1.0f, 0.0f};
};

float FaceBoundaryLength(std::span<const Segment> segments, const PatchFace& face);

bool SegmentUsable(const Segment& segment, std::span<const Anchor> anchors) {
    return segment.patchGraph && segment.anchorA >= 0 && segment.anchorB >= 0 && segment.anchorA != segment.anchorB &&
           FindAnchor(anchors, segment.anchorA) && FindAnchor(anchors, segment.anchorB) &&
           segment.renderPoints.size() >= 2u;
}

std::vector<int> CanonicalCycle(const std::vector<int>& cycle) {
    return CanonicalRetopoCycle(cycle);
}

bool HasDuplicateSegments(const std::vector<int>& segments) {
    std::set<int> seen;
    for (int segment : segments) {
        if (!seen.insert(segment).second)
            return true;
    }
    return false;
}

bool HasDuplicateAnchors(const std::vector<int>& anchors) {
    std::set<int> seen;
    for (int anchor : anchors) {
        if (!seen.insert(anchor).second)
            return true;
    }
    return false;
}

bool HasUserSegment(std::span<const Segment> segments, const std::vector<int>& segmentIds) {
    for (int segmentId : segmentIds) {
        const Segment* segment = FindSegment(segments, segmentId);
        if (segment && !segment->boundary)
            return true;
    }
    return false;
}

ProjectionFrame BuildProjectionFrame(std::span<const Anchor> anchors, const std::vector<int>& cycleAnchors) {
    ProjectionFrame frame;
    Vec3            origin{0.0f, 0.0f, 0.0f};
    Vec3            normal{0.0f, 0.0f, 0.0f};
    int             pointCount  = 0;
    int             normalCount = 0;
    for (int anchorId : cycleAnchors) {
        const Anchor* anchor = FindAnchor(anchors, anchorId);
        if (!anchor)
            continue;
        origin += anchor->point.world;
        ++pointCount;
        if (HasUsableNormal(anchor->point)) {
            normal += anchor->point.normal.Normalized();
            ++normalCount;
        }
    }

    if (pointCount > 0)
        frame.origin = origin * (1.0f / static_cast<float>(pointCount));
    if (normalCount > 0 && normal.LengthSq() > 1.0e-12f)
        frame.normal = normal.Normalized();

    const Vec3 reference = std::abs(frame.normal.y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    frame.u              = reference.Cross(frame.normal);
    if (frame.u.LengthSq() <= 1.0e-12f)
        frame.u = Vec3{1.0f, 0.0f, 0.0f};
    else
        frame.u = frame.u.Normalized();
    frame.v = frame.normal.Cross(frame.u);
    if (frame.v.LengthSq() <= 1.0e-12f)
        frame.v = Vec3{0.0f, 0.0f, 1.0f};
    else
        frame.v = frame.v.Normalized();
    return frame;
}

Vec2 ProjectToFrame(const ProjectionFrame& frame, Vec3 world) {
    const Vec3 local = world - frame.origin;
    return {local.Dot(frame.u), local.Dot(frame.v)};
}

void AppendProjectedSegmentBoundary(std::vector<Vec2>& boundary, const ProjectionFrame& frame, const Segment& segment,
                                    int fromAnchor) {
    const bool forward = fromAnchor == segment.anchorA;
    const auto append  = [&boundary, &frame](Vec3 world) {
        const Vec2 projected = ProjectToFrame(frame, world);
        if (!boundary.empty() && (boundary.back() - projected).LengthSq() <= 1.0e-12f) {
            return;
        }
        boundary.push_back(projected);
    };

    if (forward) {
        for (Vec3 point : segment.renderPoints)
            append(point);
    } else {
        for (auto it = segment.renderPoints.rbegin(); it != segment.renderPoints.rend(); ++it) {
            append(*it);
        }
    }
}

float PolygonArea2D(const std::vector<Vec2>& boundary) {
    float area = 0.0f;
    for (size_t i = 0; i < boundary.size(); ++i) {
        const Vec2 a = boundary[i];
        const Vec2 b = boundary[(i + 1u) % boundary.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return area * 0.5f;
}

float BoundarySignedArea(std::span<const Anchor> anchors, std::span<const Segment> segments,
                         const std::vector<int>& cycleAnchors, const std::vector<int>& cycleSegments) {
    if (cycleAnchors.empty() || cycleSegments.size() != cycleAnchors.size()) {
        return 0.0f;
    }

    std::vector<SurfacePoint> boundary;
    Vec3                      center{};
    size_t                    normalCount = 0;
    for (size_t i = 0; i < cycleSegments.size(); ++i) {
        const auto* segment = FindSegment(segments, cycleSegments[i]);
        if (!segment || segment->renderPoints.size() < 2u)
            return 0.0f;
        const float               length   = PolylineLength(segment->renderPoints);
        float                     distance = 0.0f;
        std::vector<SurfacePoint> points;
        for (size_t j = 0; j < segment->renderPoints.size(); ++j) {
            if (j)
                distance += Distance(segment->renderPoints[j - 1], segment->renderPoints[j]);
            auto point  = SampleSurfaceControlFrame(segment->controls, length > 0.0f ? distance / length : 0.0f);
            point.world = segment->renderPoints[j];
            points.push_back(point);
        }
        if (cycleAnchors[i] != segment->anchorA)
            std::reverse(points.begin(), points.end());
        for (size_t j = 0; j + 1u < points.size(); ++j) {
            boundary.push_back(points[j]);
            center += points[j].world;
            if (HasUsableNormal(points[j]))
                ++normalCount;
        }
    }
    if (boundary.size() < 3u)
        return 0.0f;
    center *= 1.0f / static_cast<float>(boundary.size());
    Vec3   areaVector{};
    double weightedArea = 0.0;
    for (size_t i = 0; i < boundary.size(); ++i) {
        const auto& a     = boundary[i];
        const auto& b     = boundary[(i + 1u) % boundary.size()];
        const Vec3  cross = (a.world - center).Cross(b.world - center);
        areaVector += cross;
        const Vec3 normal = (HasUsableNormal(a) ? a.normal.Normalized() : Vec3{}) +
                            (HasUsableNormal(b) ? b.normal.Normalized() : Vec3{});
        weightedArea += static_cast<double>(cross.Dot(normal)) * 0.25;
    }
    // Surface-facing area rejects exterior walks and radial ring interiors.
    // Missing normals use the same 3D-area fallback as unbound closed strokes.
    if (normalCount > 0)
        return static_cast<float>(weightedArea);
    const auto  frame         = BuildProjectionFrame(anchors, cycleAnchors);
    const float projectedArea = areaVector.Dot(frame.normal) * 0.5f;
    if (std::abs(projectedArea) > kTopologyEpsilon)
        return projectedArea;
    const float dominant =
        std::abs(areaVector.x) >= std::abs(areaVector.y) && std::abs(areaVector.x) >= std::abs(areaVector.z)
            ? areaVector.x
            : (std::abs(areaVector.y) >= std::abs(areaVector.z) ? areaVector.y : areaVector.z);
    return dominant * 0.5f;
}

float SegmentLengthById(std::span<const Segment> segments, int segmentId) {
    const Segment* segment = FindSegment(segments, segmentId);
    return segment ? PolylineLength(segment->renderPoints) : 0.0f;
}

Vec3 OutgoingDirectionFromAnchor(std::span<const Anchor> anchors, const Segment& segment, int anchorId);

float BoundaryTurnAngle(std::span<const Anchor> anchors, std::span<const Segment> segments, const PatchFace& face,
                        size_t index) {
    const size_t count = face.anchors.size();
    if (count < 3u || face.segments.size() != count || index >= count)
        return 0.0f;

    const size_t   previous = (index + count - 1u) % count;
    const Segment* incoming = FindSegment(segments, face.segments[previous]);
    const Segment* outgoing = FindSegment(segments, face.segments[index]);
    const Anchor*  anchor   = FindAnchor(anchors, face.anchors[index]);
    if (!incoming || !outgoing || !anchor)
        return 0.0f;

    auto outgoingDirection = [&](const Segment& segment) {
        return OutgoingDirectionFromAnchor(anchors, segment, face.anchors[index]);
    };

    Vec3        in        = outgoingDirection(*incoming) * -1.0f;
    Vec3        out       = outgoingDirection(*outgoing);
    const float inLength  = in.Length();
    const float outLength = out.Length();
    if (inLength <= kTopologyEpsilon || outLength <= kTopologyEpsilon)
        return 0.0f;
    in /= inLength;
    out /= outLength;
    return std::acos(std::clamp(in.Dot(out), -1.0f, 1.0f));
}

std::vector<size_t> AllBoundaryIndices(size_t count) {
    std::vector<size_t> indices;
    indices.reserve(count);
    for (size_t i = 0; i < count; ++i)
        indices.push_back(i);
    return indices;
}

std::vector<size_t> EvenBoundaryCornerIndices(std::span<const Segment> segments, const PatchFace& face,
                                              size_t targetCount) {
    const size_t count = face.anchors.size();
    if (targetCount == 0u || count == 0u)
        return {};
    if (count <= targetCount)
        return AllBoundaryIndices(count);

    std::vector<float> distances(count + 1u, 0.0f);
    for (size_t i = 0; i < count; ++i) {
        distances[i + 1u] = distances[i] + SegmentLengthById(segments, face.segments[i]);
    }
    const float total = distances.back();
    if (total <= kTopologyEpsilon)
        return AllBoundaryIndices(std::min(count, targetCount));

    std::vector<size_t> corners;
    corners.reserve(targetCount);
    for (size_t targetIndex = 0; targetIndex < targetCount; ++targetIndex) {
        const float targetDistance = total * static_cast<float>(targetIndex) / static_cast<float>(targetCount);
        size_t      best           = 0;
        float       bestDistance   = std::numeric_limits<float>::max();
        for (size_t i = 0; i < count; ++i) {
            const float distance = std::abs(distances[i] - targetDistance);
            if (distance < bestDistance) {
                bestDistance = distance;
                best         = i;
            }
        }
        if (std::find(corners.begin(), corners.end(), best) == corners.end())
            corners.push_back(best);
    }
    for (size_t i = 0; corners.size() < targetCount && i < count; ++i) {
        if (std::find(corners.begin(), corners.end(), i) == corners.end())
            corners.push_back(i);
    }
    std::sort(corners.begin(), corners.end());
    return corners;
}

std::vector<size_t> GeometricCornerIndices(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                           const PatchFace& face) {
    const size_t count = face.anchors.size();
    if (count <= 2u)
        return AllBoundaryIndices(count);
    std::vector<size_t> corners;
    for (size_t i = 0; i < count; ++i) {
        const auto* incoming = FindSegment(segments, face.segments[(i + count - 1u) % count]);
        const int   flag     = incoming->anchorB == face.anchors[i] ? incoming->cornerB : incoming->cornerA;
        if (flag == 1 || (flag < 0 && BoundaryTurnAngle(anchors, segments, face, i) >= 0.35f))
            corners.push_back(i);
    }
    if (corners.size() >= 2u)
        return corners;
    // Smooth closed boundaries receive virtual logical corners. Junctions on
    // a straight-through side are not automatically corners of that patch.
    auto virtualCorners = EvenBoundaryCornerIndices(segments, face, std::min<size_t>(count, 4u));
    for (size_t corner : corners)
        if (std::find(virtualCorners.begin(), virtualCorners.end(), corner) == virtualCorners.end())
            virtualCorners.push_back(corner);
    std::sort(virtualCorners.begin(), virtualCorners.end());
    return virtualCorners;
}

void RotateFaceToLowestAnchor(PatchFace& face) {
    const size_t count = face.anchors.size();
    if (count == 0u || face.segments.size() != count)
        return;

    const auto   lowest = std::min_element(face.anchors.begin(), face.anchors.end());
    const size_t offset = static_cast<size_t>(std::distance(face.anchors.begin(), lowest));
    if (offset == 0u)
        return;

    std::rotate(face.anchors.begin(), face.anchors.begin() + static_cast<std::ptrdiff_t>(offset), face.anchors.end());
    std::rotate(face.segments.begin(), face.segments.begin() + static_cast<std::ptrdiff_t>(offset),
                face.segments.end());
}

bool FinalizeGeometricCycleFace(std::span<const Anchor> anchors, std::span<const Segment> segments, PatchFace& face,
                                float minimumAreaRatio = 0.1f) {
    if (face.anchors.size() < 2u || face.segments.size() != face.anchors.size() ||
        HasDuplicateSegments(face.segments) || HasDuplicateAnchors(face.anchors)) {
        return false;
    }

    float signedArea = BoundarySignedArea(anchors, segments, face.anchors, face.segments);
    // Parallel graph edges can bound a genuine curved lens. A straight
    // out-and-back pair has no area and must not become a patch.
    const float perimeter = FaceBoundaryLength(segments, face);
    // The paper's normal-weighted area guard (lambda = 0.1) rejects
    // collapsed/radial closures as well as exterior walks.
    if (signedArea <= (minimumAreaRatio / (4.0f * 3.14159265358979323846f)) * perimeter * perimeter)
        return false;

    RotateFaceToLowestAnchor(face);
    face.area          = std::abs(signedArea);
    face.cornerIndices = GeometricCornerIndices(anchors, segments, face);
    return face.cornerIndices.size() >= 2u;
}

float FaceBoundaryLength(std::span<const Segment> segments, const PatchFace& face) {
    float length = 0.0f;
    for (int segmentId : face.segments)
        length += SegmentLengthById(segments, segmentId);
    return length;
}

ProjectionFrame BuildAnchorTangentFrame(std::span<const Anchor> anchors, int anchorId) {
    ProjectionFrame frame;

    const Anchor* anchor = FindAnchor(anchors, anchorId);
    if (anchor) {
        frame.origin = anchor->point.world;
        if (HasUsableNormal(anchor->point))
            frame.normal = anchor->point.normal.Normalized();
    }

    const Vec3 reference = std::abs(frame.normal.y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    frame.u              = reference.Cross(frame.normal);
    if (frame.u.LengthSq() <= 1.0e-12f)
        frame.u = {1.0f, 0.0f, 0.0f};
    else
        frame.u = frame.u.Normalized();

    frame.v = frame.normal.Cross(frame.u);
    if (frame.v.LengthSq() <= 1.0e-12f)
        frame.v = {0.0f, 0.0f, 1.0f};
    else
        frame.v = frame.v.Normalized();
    return frame;
}

Vec3 OutgoingDirectionFromAnchor(std::span<const Anchor> anchors, const Segment& segment, int fromAnchor) {
    const Anchor* anchor = FindAnchor(anchors, fromAnchor);
    if (!anchor)
        return {1.0f, 0.0f, 0.0f};

    const float endpointTolerance = std::max(PolylineLength(segment.renderPoints) * 1.0e-5f, 1.0e-7f);
    auto        usableDirection   = [&](Vec3 point) -> std::optional<Vec3> {
        const Vec3 direction = point - anchor->point.world;
        return direction.LengthSq() > endpointTolerance * endpointTolerance ? std::optional<Vec3>(direction)
                                                                            : std::nullopt;
    };

    if (fromAnchor == segment.anchorA) {
        for (size_t i = 1u; i < segment.renderPoints.size(); ++i) {
            if (std::optional<Vec3> direction = usableDirection(segment.renderPoints[i])) {
                return *direction;
            }
        }
        for (size_t i = 1u; i < segment.controls.size(); ++i) {
            if (std::optional<Vec3> direction = usableDirection(segment.controls[i].world)) {
                return *direction;
            }
        }
    } else {
        for (size_t i = segment.renderPoints.size(); i-- > 0u;) {
            if (std::optional<Vec3> direction = usableDirection(segment.renderPoints[i])) {
                return *direction;
            }
        }
        for (size_t i = segment.controls.size(); i-- > 0u;) {
            if (std::optional<Vec3> direction = usableDirection(segment.controls[i].world)) {
                return *direction;
            }
        }
    }

    const int otherAnchor = fromAnchor == segment.anchorA ? segment.anchorB : segment.anchorA;
    if (const Anchor* other = FindAnchor(anchors, otherAnchor))
        return other->point.world - anchor->point.world;
    return {1.0f, 0.0f, 0.0f};
}

float OutgoingAngleAtAnchor(std::span<const Anchor> anchors, const Segment& segment, int fromAnchor) {
    const ProjectionFrame frame    = BuildAnchorTangentFrame(anchors, fromAnchor);
    Vec3                  outgoing = OutgoingDirectionFromAnchor(anchors, segment, fromAnchor);
    outgoing -= frame.normal * outgoing.Dot(frame.normal);

    Vec2 direction{outgoing.Dot(frame.u), outgoing.Dot(frame.v)};
    if (direction.LengthSq() <= 1.0e-12f)
        direction = {1.0f, 0.0f};
    return std::atan2(direction.y, direction.x);
}

std::vector<int> SortIncidentSegmentsByLocalAngle(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                                  int anchorId, std::vector<int> segmentIds) {
    segmentIds.erase(std::remove_if(segmentIds.begin(), segmentIds.end(),
                                    [&](int segmentId) { return FindSegment(segments, segmentId) == nullptr; }),
                     segmentIds.end());
    std::sort(segmentIds.begin(), segmentIds.end(), [&](int lhs, int rhs) {
        const Segment* lhsSegment = FindSegment(segments, lhs);
        const Segment* rhsSegment = FindSegment(segments, rhs);
        const float    lhsAngle   = lhsSegment ? OutgoingAngleAtAnchor(anchors, *lhsSegment, anchorId) : 0.0f;
        const float    rhsAngle   = rhsSegment ? OutgoingAngleAtAnchor(anchors, *rhsSegment, anchorId) : 0.0f;
        if (std::abs(lhsAngle - rhsAngle) > kTopologyEpsilon)
            return lhsAngle < rhsAngle;
        return lhs < rhs;
    });
    segmentIds.erase(std::unique(segmentIds.begin(), segmentIds.end()), segmentIds.end());
    return segmentIds;
}

const AnchorSegmentOrder* FindAnchorSegmentOrder(std::span<const AnchorSegmentOrder> orders, int anchorId) {
    for (const AnchorSegmentOrder& order : orders) {
        if (order.anchorId == anchorId)
            return &order;
    }
    return nullptr;
}

std::vector<int> RepairAnchorSegmentOrder(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                          int anchorId, const std::vector<int>& incidentSegmentIds,
                                          const AnchorSegmentOrder* previousOrder) {
    auto repaired = SortIncidentSegmentsByLocalAngle(anchors, segments, anchorId, incidentSegmentIds);
    if (previousOrder) {
        for (int segmentId : previousOrder->segmentIds) {
            const auto first = std::find(repaired.begin(), repaired.end(), segmentId);
            if (first == repaired.end())
                continue;
            std::rotate(repaired.begin(), first, repaired.end());
            break;
        }
    }
    return repaired;
}

std::unordered_map<int, std::vector<int>> BuildIncidentSegmentIds(std::span<const Anchor>  anchors,
                                                                  std::span<const Segment> segments) {
    std::unordered_map<int, std::vector<int>> incident;
    incident.reserve(anchors.size());
    for (const Segment& segment : segments) {
        if (!SegmentUsable(segment, anchors))
            continue;
        incident[segment.anchorA].push_back(segment.id);
        incident[segment.anchorB].push_back(segment.id);
    }
    return incident;
}

void SortFacesById(std::vector<PatchFace>& faces) {
    std::sort(faces.begin(), faces.end(), [](const PatchFace& lhs, const PatchFace& rhs) { return lhs.id < rhs.id; });
}

} // namespace

namespace {
RetopoBoundaryNetwork BuildCurveHalfedges(MeshingGuideView guides, std::span<const AnchorSegmentOrder> orders = {}) {
    RetopoBoundaryNetwork network;
    auto                  fail = [&](const char* reason) {
        network.error   = reason;
        network.meshing = {};
        return network;
    };
    std::map<int, int>              forward;
    std::map<int, std::vector<int>> outgoing;
    std::vector<const Segment*>     sorted;
    size_t                          denseSamples = 0;
    for (const auto& segment : guides.segments) {
        if (segment.patchGraph)
            denseSamples += segment.renderPoints.size();
        if (denseSamples > 500000u)
            return fail("Retopo curve network exceeds its work budget. Simplify or split the setup.");
        sorted.push_back(&segment);
    }
    std::sort(sorted.begin(), sorted.end(), [](auto a, auto b) { return a->id < b->id; });
    for (const auto* segment : sorted) {
        if (!segment->patchGraph || !SegmentRenderable(*segment))
            continue;
        if (!FindAnchor(guides, segment->anchorA) || !FindAnchor(guides, segment->anchorB) ||
            forward.contains(segment->id))
            return fail("Retopo network has invalid curve connectivity.");
        const int first      = static_cast<int>(network.halfedges.size());
        forward[segment->id] = first;
        network.halfedges.push_back({segment->id, segment->anchorA, segment->anchorB, first + 1});
        network.halfedges.push_back({segment->id, segment->anchorB, segment->anchorA, first});
        outgoing[segment->anchorA].push_back(first);
        outgoing[segment->anchorB].push_back(first + 1);
    }
    for (auto& [anchor, edges] : outgoing) {
        const auto frame = BuildAnchorTangentFrame(guides.anchors, anchor);
        auto       angle = [&](int edge) {
            const auto& h         = network.halfedges[edge];
            const auto* s         = FindSegment(guides, h.segmentId);
            const bool  reverse   = edge != forward.at(h.segmentId);
            const auto& points    = s->renderPoints;
            Vec3        direction = reverse ? points[points.size() - 2u] - points.back() : points[1] - points.front();
            if (s->anchorA != s->anchorB)
                direction = OutgoingDirectionFromAnchor(guides.anchors, *s, anchor);
            return std::atan2(direction.Dot(frame.v), direction.Dot(frame.u));
        };
        std::sort(edges.begin(), edges.end(), [&](int a, int b) {
            const float aa = angle(a), bb = angle(b);
            return aa != bb ? aa < bb : a < b;
        });
        std::vector<int> ids;
        for (int edge : edges)
            ids.push_back(network.halfedges[edge].segmentId);
        const std::set<int> unique(ids.begin(), ids.end());
        if (unique.size() == ids.size() && !orders.empty()) {
            const auto repaired = RepairAnchorSegmentOrder(guides.anchors, guides.segments, anchor, ids,
                                                           FindAnchorSegmentOrder(orders, anchor));
            std::sort(edges.begin(), edges.end(), [&](int a, int b) {
                return std::find(repaired.begin(), repaired.end(), network.halfedges[a].segmentId) <
                       std::find(repaired.begin(), repaired.end(), network.halfedges[b].segmentId);
            });
        }
        for (size_t i = 0; i < edges.size(); ++i)
            network.halfedges[network.halfedges[edges[i]].twin].next = edges[(i + edges.size() - 1u) % edges.size()];
    }
    return network;
}
} // namespace

bool SplitRetopoNetworkIntersections(Snapshot& target, std::string& error,
                                     std::span<const RetopoSurfaceCrossing> surfaceCrossings, bool findWorldCrossings) {
    error.clear();
    Snapshot source = target;
    std::sort(source.segments.begin(), source.segments.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    bool               changed = false;
    std::map<int, int> aliases;
    auto               resolve = [&](int id) {
        while (aliases.contains(id))
            id = aliases.at(id);
        return id;
    };
    struct Span {
        size_t segment = 0, edge = 0;
        float  distance = 0.0f, length = 0.0f;
        Vec3   a, b;
    };
    std::vector<Span>  spans;
    std::vector<float> lengths(source.segments.size());
    const float        limit = std::numeric_limits<float>::max();
    Vec3               low{limit, limit, limit}, high{-limit, -limit, -limit};
    auto               coordinate = [](Vec3& p, int k) -> float& { return k == 0 ? p.x : (k == 1 ? p.y : p.z); };
    for (size_t i = 0; i < source.segments.size(); ++i) {
        const auto& s = source.segments[i];
        if (!s.patchGraph || s.renderPoints.size() < 2u)
            continue;
        float distance = 0.0f;
        for (size_t j = 1; j < s.renderPoints.size(); ++j) {
            auto a = s.renderPoints[j - 1u], b = s.renderPoints[j];
            for (int k = 0; k < 3; ++k) {
                coordinate(low, k)  = std::min({coordinate(low, k), coordinate(a, k), coordinate(b, k)});
                coordinate(high, k) = std::max({coordinate(high, k), coordinate(a, k), coordinate(b, k)});
            }
            const float length = Distance(a, b);
            if (length > 1e-8f)
                spans.push_back({i, j - 1u, distance, length, a, b});
            if (spans.size() > 500000u) {
                error = "Retopo curve network exceeds its intersection work budget.";
                return false;
            }
            distance += length;
        }
        lengths[i] = distance;
    }
    if (spans.empty())
        return false;
    const Vec3  size           = high - low;
    const int   axis           = size.x >= size.y && size.x >= size.z ? 0 : (size.y >= size.z ? 1 : 2);
    const float tolerance      = std::max(size.Length() * 2e-5f, 1e-6f);
    const float exactTolerance = std::max(tolerance * 0.01f, 1e-7f);
    auto        minimum        = [&](Span p, int k) { return std::min(coordinate(p.a, k), coordinate(p.b, k)); };
    auto        maximum        = [&](Span p, int k) { return std::max(coordinate(p.a, k), coordinate(p.b, k)); };
    std::sort(spans.begin(), spans.end(), [&](const auto& a, const auto& b) {
        const float x = minimum(a, axis), y = minimum(b, axis);
        return x != y ? x < y : std::pair{a.segment, a.edge} < std::pair{b.segment, b.edge};
    });
    struct Cut {
        float        t      = 0.0f;
        int          anchor = -1;
        SurfacePoint point;
    };
    std::vector<std::vector<Cut>> cuts(source.segments.size());
    auto                          endpoint = [&](size_t segment, float t) {
        const auto& s       = source.segments[segment];
        const float epsilon = tolerance / std::max(lengths[segment], tolerance);
        return t <= epsilon ? s.anchorA : (t >= 1.0f - epsilon ? s.anchorB : -1);
    };
    auto insertAt = [&](size_t segmentA, float x, size_t segmentB, float y, SurfacePoint point, bool intrinsic) {
        int anchor = endpoint(segmentA, x), other = endpoint(segmentB, y);
        if (anchor >= 0) {
            x      = x < 0.5f ? 0.0f : 1.0f;
            anchor = resolve(anchor);
        }
        if (other >= 0) {
            y     = y < 0.5f ? 0.0f : 1.0f;
            other = resolve(other);
        }
        if (anchor >= 0 && anchor == other)
            return;
        if (anchor >= 0 && other >= 0) {
            aliases[std::max(anchor, other)] = std::min(anchor, other);
            anchor                           = std::min(anchor, other);
            changed                          = true;
        }
        if (anchor < 0)
            anchor = other;
        if (anchor < 0) {
            if (intrinsic) {
                for (auto [segment, t] : {std::pair{segmentA, x}, std::pair{segmentB, y}})
                    for (const auto& existing : cuts[segment])
                        if (std::abs(existing.t - t) * lengths[segment] <= exactTolerance) {
                            const int existingAnchor = resolve(existing.anchor);
                            if (anchor < 0) {
                                anchor = existingAnchor;
                                point  = existing.point;
                            } else if (anchor != existingAnchor) {
                                aliases[std::max(anchor, existingAnchor)] = std::min(anchor, existingAnchor);
                                anchor                                    = std::min(anchor, existingAnchor);
                                changed                                   = true;
                            }
                            break;
                        }
            } else {
                bool found = false;
                for (const auto& list : cuts) {
                    for (const auto& existing : list)
                        if (existing.point.objectId == point.objectId &&
                            DistanceSq(existing.point.world, point.world) < tolerance * tolerance) {
                            anchor = resolve(existing.anchor);
                            point  = existing.point;
                            found  = true;
                            break;
                        }
                    if (found)
                        break;
                }
            }
        }
        if (anchor < 0) {
            Anchor vertex;
            vertex.id = anchor  = source.nextAnchorId++;
            vertex.point        = point;
            vertex.intersection = true;
            source.anchors.push_back(vertex);
            changed = true;
        } else
            point = FindAnchor(std::span<const Anchor>(source.anchors), anchor)->point;
        cuts[segmentA].push_back({x, anchor, point});
        cuts[segmentB].push_back({y, anchor, point});
    };
    auto insert = [&](const Span& a, float ta, const Span& b, float tb) {
        const float x  = (a.distance + ta * a.length) / lengths[a.segment],
                    y  = (b.distance + tb * b.length) / lengths[b.segment];
        const auto  pa = SampleSegmentSurfacePoint(source.segments[a.segment], x),
                    pb = SampleSegmentSurfacePoint(source.segments[b.segment], y);
        if (pa.objectId != pb.objectId || (pa.hasNormal && pb.hasNormal && pa.normal.Dot(pb.normal) < 0.5f))
            return;
        SurfacePoint point = pa;
        point.world        = (a.a + (a.b - a.a) * ta + b.a + (b.b - b.a) * tb) * 0.5f;
        insertAt(a.segment, x, b.segment, y, std::move(point), false);
    };
    std::map<int, size_t> segmentIndex;
    for (size_t i = 0; i < source.segments.size(); ++i)
        segmentIndex[source.segments[i].id] = i;
    for (const auto& crossing : surfaceCrossings) {
        if (!segmentIndex.contains(crossing.segmentA) || !segmentIndex.contains(crossing.segmentB)) {
            error = "Retopo surface crossing references an absent guide.";
            return false;
        }
        insertAt(segmentIndex.at(crossing.segmentA), crossing.parameterA, segmentIndex.at(crossing.segmentB),
                 crossing.parameterB, crossing.point, true);
    }
    std::vector<size_t> active;
    size_t              checks = 0;
    for (size_t i = 0; findWorldCrossings && i < spans.size(); ++i) {
        const auto& a = spans[i];
        std::erase_if(active, [&](size_t j) { return maximum(spans[j], axis) < minimum(a, axis) - tolerance; });
        for (size_t j : active) {
            if (++checks > 10000000u) {
                error = "Retopo curve intersections exceed the network work budget.";
                return false;
            }
            const auto& b = spans[j];
            if (a.segment == b.segment && (a.edge + 1u == b.edge || b.edge + 1u == a.edge))
                continue;
            bool overlaps = true;
            for (int k = 0; k < 3; ++k)
                if (maximum(a, k) < minimum(b, k) - tolerance || maximum(b, k) < minimum(a, k) - tolerance)
                    overlaps = false;
            if (!overlaps)
                continue;
            const Vec3  u = a.b - a.a, v = b.b - b.a, w = a.a - b.a;
            const float uu = u.Dot(u), vv = v.Dot(v), uv = u.Dot(v), uw = u.Dot(w), vw = v.Dot(w);
            const float determinant = uu * vv - uv * uv;
            if (determinant > uu * vv * 1e-7f) {
                const float x = (uv * vw - vv * uw) / determinant, y = (uu * vw - uv * uw) / determinant;
                if (x < -1e-5f || x > 1.0f + 1e-5f || y < -1e-5f || y > 1.0f + 1e-5f)
                    continue;
                const Vec3  point     = a.a + u * std::clamp(x, 0.0f, 1.0f);
                bool        sharedTip = false;
                const auto& first     = source.segments[a.segment];
                const auto& second    = source.segments[b.segment];
                for (int anchor : {first.anchorA, first.anchorB})
                    if ((anchor == second.anchorA || anchor == second.anchorB) &&
                        DistanceSq(point, FindAnchor(std::span<const Anchor>(source.anchors), anchor)->point.world) <
                            tolerance * tolerance * 16.0f)
                        sharedTip = true;
                const float localTol =
                    std::min(tolerance, std::max(std::min(lengths[a.segment], lengths[b.segment]) * 0.1f, exactTolerance));
                const float epsilon = a.segment == b.segment ? exactTolerance : localTol;
                if (!sharedTip && DistanceSq(point, b.a + v * std::clamp(y, 0.0f, 1.0f)) <= epsilon * epsilon)
                    insert(a, std::clamp(x, 0.0f, 1.0f), b, std::clamp(y, 0.0f, 1.0f));
            } else if (a.segment != b.segment && u.Cross(w).LengthSq() <= exactTolerance * exactTolerance * uu) {
                for (float x : {0.0f, 1.0f}) {
                    const float y = (a.a + u * x - b.a).Dot(v) / vv;
                    if (y >= 0.0f && y <= 1.0f)
                        insert(a, x, b, y);
                }
                for (float y : {0.0f, 1.0f}) {
                    const float x = (b.a + v * y - a.a).Dot(u) / uu;
                    if (x >= 0.0f && x <= 1.0f)
                        insert(a, x, b, y);
                }
            }
        }
        active.push_back(i);
    }
    for (size_t i = 0; i < source.segments.size(); ++i) {
        auto& list = cuts[i];
        if (list.empty())
            continue;
        const auto& original = source.segments[i];
        const int   first = resolve(original.anchorA), last = resolve(original.anchorB);
        list.push_back({0.0f, first, FindAnchor(std::span<const Anchor>(source.anchors), first)->point});
        list.push_back({1.0f, last, FindAnchor(std::span<const Anchor>(source.anchors), last)->point});
        for (auto& cut : list)
            cut.anchor = resolve(cut.anchor);
        std::sort(list.begin(), list.end(),
                  [](const auto& a, const auto& b) { return a.t != b.t ? a.t < b.t : a.anchor < b.anchor; });
        std::vector<Cut> merged;
        merged.reserve(list.size());
        for (const auto& cut : list) {
            if (!merged.empty() && (cut.t - merged.back().t) * lengths[i] < tolerance) {
                const int keep = resolve(merged.back().anchor);
                const int drop = resolve(cut.anchor);
                if (keep != drop) {
                    const int survivor = std::min(keep, drop);
                    aliases[std::max(keep, drop)] = survivor;
                    merged.back().anchor          = survivor;
                    changed                       = true;
                }
            } else {
                merged.push_back(cut);
            }
        }
        list = std::move(merged);
    }

    std::vector<Segment>            split;
    std::map<int, std::vector<int>> replacement;
    for (size_t i = 0; i < source.segments.size(); ++i) {
        const auto& original = source.segments[i];
        auto&       list     = cuts[i];
        if (list.size() <= 2u) {
            auto arc                 = original;
            arc.anchorA              = resolve(arc.anchorA);
            arc.anchorB              = resolve(arc.anchorB);
            replacement[original.id] = {original.id};
            split.push_back(std::move(arc));
            continue;
        }
        for (auto& cut : list)
            cut.anchor = resolve(cut.anchor);
        changed = changed || list.size() > 2u;
        std::vector<float> divisionLengths;
        for (size_t j = 1; j < list.size(); ++j)
            divisionLengths.push_back(list[j].t - list[j - 1u].t);
        const auto divisions = PartitionRetopoDivisions(original.divisions, divisionLengths, error);
        if (!error.empty())
            return false;
        for (size_t j = 1; j < list.size(); ++j) {
            Segment arc   = original;
            arc.divisions = divisions[j - 1u];
            arc.id        = j == 1u ? original.id : source.nextSegmentId++;
            if (original.closed && !arc.loopId)
                arc.loopId = original.id;
            arc.anchorA = list[j - 1u].anchor;
            arc.anchorB = list[j].anchor;
            arc.closed  = arc.anchorA == arc.anchorB;
            arc.cornerA = j == 1u ? original.cornerA : -1;
            arc.cornerB = j + 1u == list.size() ? original.cornerB : -1;
            arc.controls.clear();
            arc.renderPoints.clear();
            arc.controls.push_back(list[j - 1u].point);
            float distance = 0.0f;
            for (size_t k = 1; k < original.renderPoints.size(); ++k) {
                distance += Distance(original.renderPoints[k - 1u], original.renderPoints[k]);
                const float t = distance / lengths[i];
                if (t <= list[j - 1u].t || t >= list[j].t)
                    continue;
                auto point  = SampleSurfaceControlFrame(original.controls, t);
                point.world = original.renderPoints[k];
                arc.controls.push_back(point);
            }
            arc.controls.push_back(list[j].point);
            for (const auto& point : arc.controls)
                arc.renderPoints.push_back(point.world);
            arc.boundaryT0 = original.boundaryT0 + (original.boundaryT1 - original.boundaryT0) * list[j - 1u].t;
            arc.boundaryT1 = original.boundaryT0 + (original.boundaryT1 - original.boundaryT0) * list[j].t;
            replacement[original.id].push_back(arc.id);
            split.push_back(std::move(arc));
        }
    }
    source.segments = std::move(split);
    std::map<std::pair<int, int>, std::vector<size_t>> byEndpoints;
    std::set<size_t>                                   duplicate;
    std::map<int, int>                                 duplicateIds;
    for (size_t i = 0; i < source.segments.size(); ++i) {
        auto& s          = source.segments[i];
        auto& candidates = byEndpoints[std::minmax(s.anchorA, s.anchorB)];
        bool  found      = false;
        for (size_t j : candidates) {
            auto&      other   = source.segments[j];
            const bool reverse = s.anchorA != other.anchorA;
            bool       same    = true;
            for (float t : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f})
                if (DistanceSq(SampleSegmentSurfacePoint(s, t).world,
                        SampleSegmentSurfacePoint(other, reverse ? 1.0f - t : t).world) > tolerance * tolerance)
                    same = false;
            if (!same || s.controls.front().objectId != other.controls.front().objectId)
                continue;
            if (other.divisions && s.divisions && other.divisions != s.divisions) {
                error = "Coincident guides prescribe conflicting division counts.";
                return false;
            }
            if (!other.divisions)
                other.divisions = s.divisions;
            if (!other.loopId)
                other.loopId = s.loopId;
            duplicateIds[s.id] = other.id;
            changed            = true;
            duplicate.insert(i);
            found = true;
            break;
        }
        if (!found)
            candidates.push_back(i);
    }
    if (!changed)
        return false;
    for (auto& face : source.faces) {
        PatchFace expanded = face;
        expanded.anchors.clear();
        expanded.segments.clear();
        expanded.cornerIndices.clear();
        for (size_t i = 0; i < face.segments.size(); ++i) {
            if (std::find(face.cornerIndices.begin(), face.cornerIndices.end(), i) != face.cornerIndices.end())
                expanded.cornerIndices.push_back(expanded.anchors.size());
            auto parts = replacement.at(face.segments[i]);
            if (FindSegment(std::span<const Segment>(source.segments), parts.front())->anchorA !=
                resolve(face.anchors[i]))
                std::reverse(parts.begin(), parts.end());
            int from = resolve(face.anchors[i]);
            for (int id : parts) {
                const auto* s = FindSegment(std::span<const Segment>(source.segments), id);
                expanded.anchors.push_back(from);
                expanded.segments.push_back(duplicateIds.contains(id) ? duplicateIds.at(id) : id);
                from = s->anchorA == from ? s->anchorB : s->anchorA;
            }
        }
        face = std::move(expanded);
    }
    std::vector<Segment> unique;
    for (size_t i = 0; i < source.segments.size(); ++i)
        if (!duplicate.contains(i))
            unique.push_back(std::move(source.segments[i]));
    source.segments = std::move(unique);
    std::erase_if(source.anchors, [&](const auto& a) { return aliases.contains(a.id); });
    for (auto& cycle : source.suppressedPatchAnchorCycles)
        for (int& id : cycle)
            id = resolve(id);
    source.anchorSegmentOrders = BuildRetopoAnchorSegmentOrders(source.anchors, source.segments, {});
    source.faces = BuildRetopoPatchFaces(source.anchors, source.segments, source.anchorSegmentOrders, source.faces,
                                         source.nextFaceId);
    target       = std::move(source);
    return true;
}

RetopoBoundaryNetwork BuildRetopoBoundaryNetwork(MeshingGuideView guides) {
    auto network = BuildCurveHalfedges(guides);
    if (!network.error.empty())
        return network;
    auto fail = [&](const char* reason) {
        network.error   = reason;
        network.meshing = {};
        return network;
    };
    std::map<int, int>              forward;
    std::map<int, std::vector<int>> outgoing;
    for (size_t i = 0; i < network.halfedges.size(); ++i) {
        const auto& h = network.halfedges[i];
        if (i % 2u == 0u)
            forward[h.segmentId] = static_cast<int>(i);
        outgoing[h.fromAnchor].push_back(static_cast<int>(i));
    }
    std::map<int, std::vector<int>> faceEdges;
    for (const auto& face : guides.faces) {
        if (faceEdges.contains(face.id))
            return fail("Retopo network has duplicate patch identities.");
        if (face.anchors.empty() || face.anchors.size() != face.segments.size())
            return fail("Retopo patch has an invalid directed boundary.");
        auto&      edges   = faceEdges[face.id];
        const auto corners = face.cornerIndices.empty() ? GeometricCornerIndices(guides.anchors, guides.segments, face)
                                                        : face.cornerIndices;
        for (size_t i = 0; i < face.segments.size(); ++i) {
            const auto found = forward.find(face.segments[i]);
            if (found == forward.end())
                return fail("Retopo patch references a missing boundary curve.");
            int index = found->second;
            if (network.halfedges[index].fromAnchor != face.anchors[i])
                ++index;
            if (face.segments.size() == 1u &&
                BoundarySignedArea(guides.anchors, guides.segments, face.anchors, face.segments) < 0.0f)
                ++index;
            auto& h = network.halfedges[index];
            if (h.fromAnchor != face.anchors[i] || h.toAnchor != face.anchors[(i + 1u) % face.anchors.size()])
                return fail("Retopo patch boundary is not a closed directed walk.");
            if (h.patchId >= 0)
                return fail("Two Retopo patches claim the same side of a boundary.");
            h.patchId        = face.id;
            const size_t tip = (i + 1u) % face.anchors.size();
            h.corner         = std::find(corners.begin(), corners.end(), tip) != corners.end();
            edges.push_back(index);
        }
        for (size_t i = 0; i < edges.size(); ++i)
            network.halfedges[edges[i]].next = edges[(i + 1u) % edges.size()];
    }
    std::set<int> stops;
    for (const auto& [anchor, edges] : outgoing) {
        if (edges.size() != 2u)
            stops.insert(anchor);
        const auto* point = FindAnchor(guides, anchor);
        if (point && point->boundary)
            stops.insert(anchor);
    }
    for (const auto& h : network.halfedges) {
        if (h.corner)
            stops.insert(h.toAnchor);
        const auto* segment = FindSegment(guides, h.segmentId);
        if (segment->boundary || segment->divisions > 0 || segment->sourceSegmentId > 0) {
            stops.insert(h.fromAnchor);
            stops.insert(h.toAnchor);
        }
    }
    std::vector<int> starts;
    for (size_t i = 0; i < network.halfedges.size(); ++i)
        starts.push_back(static_cast<int>(i));
    std::stable_sort(starts.begin(), starts.end(), [&](int a, int b) {
        return stops.contains(network.halfedges[a].fromAnchor) > stops.contains(network.halfedges[b].fromAnchor);
    });
    for (int start : starts) {
        if (network.halfedges[start].halfchain >= 0)
            continue;
        RetopoHalfchain chain, opposite;
        int             at = start;
        do {
            chain.halfedges.push_back(at);
            const auto& h = network.halfedges[at];
            if (stops.contains(h.toAnchor))
                break;
            const auto& adjacent = outgoing.at(h.toAnchor);
            const int   next     = adjacent[0] == h.twin ? adjacent[1] : adjacent[0];
            if (network.halfedges[next].patchId != h.patchId ||
                network.halfedges[network.halfedges[next].twin].patchId != network.halfedges[h.twin].patchId)
                break;
            at = next;
        } while (at != start && chain.halfedges.size() <= network.halfedges.size());
        const int first  = static_cast<int>(network.halfchains.size());
        chain.twin       = first + 1;
        opposite.twin    = first;
        chain.boundaryId = std::numeric_limits<int>::max();
        for (int index : chain.halfedges)
            chain.boundaryId = std::min(chain.boundaryId, network.halfedges[index].segmentId);
        opposite.boundaryId = chain.boundaryId;
        chain.patchId       = network.halfedges[start].patchId;
        opposite.patchId    = network.halfedges[network.halfedges[start].twin].patchId;
        for (auto it = chain.halfedges.rbegin(); it != chain.halfedges.rend(); ++it)
            opposite.halfedges.push_back(network.halfedges[*it].twin);
        for (int index : chain.halfedges)
            network.halfedges[index].halfchain = first;
        for (int index : opposite.halfedges)
            network.halfedges[index].halfchain = first + 1;
        Segment curve = *FindSegment(guides, network.halfedges[start].segmentId);
        curve.id      = chain.boundaryId;
        curve.anchorA = network.halfedges[start].fromAnchor;
        curve.anchorB = network.halfedges[chain.halfedges.back()].toAnchor;
        curve.closed  = curve.anchorA == curve.anchorB;
        if (chain.halfedges.size() > 1u) {
            curve.controls.clear();
            curve.renderPoints.clear();
            for (int index : chain.halfedges) {
                const auto&               h        = network.halfedges[index];
                const auto*               original = FindSegment(guides, h.segmentId);
                const bool                reverse  = index != forward.at(h.segmentId);
                const float               length   = PolylineLength(original->renderPoints);
                float                     distance = 0.0f;
                std::vector<SurfacePoint> points;
                for (size_t i = 0; i < original->renderPoints.size(); ++i) {
                    if (i)
                        distance += Distance(original->renderPoints[i - 1u], original->renderPoints[i]);
                    auto p  = SampleSurfaceControlFrame(original->controls, length > 0.0f ? distance / length : 0.0f);
                    p.world = original->renderPoints[i];
                    points.push_back(p);
                }
                if (reverse)
                    std::reverse(points.begin(), points.end());
                for (size_t i = curve.controls.empty() ? 0u : 1u; i < points.size(); ++i) {
                    curve.controls.push_back(points[i]);
                    curve.renderPoints.push_back(points[i].world);
                }
            }
        } else if (start != forward.at(curve.id)) {
            std::reverse(curve.controls.begin(), curve.controls.end());
            std::reverse(curve.renderPoints.begin(), curve.renderPoints.end());
            std::swap(curve.boundaryT0, curve.boundaryT1);
        }
        network.meshing.segments.push_back(std::move(curve));
        network.halfchains.push_back(std::move(chain));
        network.halfchains.push_back(std::move(opposite));
    }
    for (const auto& face : guides.faces) {
        const auto& edges    = faceEdges.at(face.id);
        PatchFace   compiled = face;
        compiled.anchors.clear();
        compiled.segments.clear();
        compiled.cornerIndices.clear();
        size_t start = 0;
        for (size_t i = 0; i < edges.size(); ++i)
            if (network.halfedges[edges[i]].halfchain !=
                network.halfedges[edges[(i + edges.size() - 1u) % edges.size()]].halfchain) {
                start = i;
                break;
            }
        int last = -1;
        for (size_t i = 0; i < edges.size(); ++i) {
            const size_t j = (start + i) % edges.size();
            const auto&  h = network.halfedges[edges[j]];
            if (h.halfchain == last)
                continue;
            last              = h.halfchain;
            const auto& chain = network.halfchains[last];
            if (network.halfedges[edges[(j + edges.size() - 1u) % edges.size()]].corner)
                compiled.cornerIndices.push_back(compiled.anchors.size());
            compiled.anchors.push_back(network.halfedges[chain.halfedges.front()].fromAnchor);
            compiled.segments.push_back(chain.boundaryId);
        }
        if (compiled.anchors.size() == 1u)
            compiled.cornerIndices = {0u};
        network.meshing.faces.push_back(std::move(compiled));
    }
    for (const auto& anchor : guides.anchors) {
        if (std::any_of(network.meshing.segments.begin(), network.meshing.segments.end(),
                        [&](const auto& s) { return s.anchorA == anchor.id || s.anchorB == anchor.id; }))
            network.meshing.anchors.push_back(anchor);
        network.meshing.nextAnchorId = std::max(network.meshing.nextAnchorId, anchor.id + 1);
    }
    for (const auto& s : guides.segments)
        network.meshing.nextSegmentId = std::max(network.meshing.nextSegmentId, s.id + 1);
    for (const auto& f : guides.faces)
        network.meshing.nextFaceId = std::max(network.meshing.nextFaceId, f.id + 1);
    const auto coarse = std::move(network.halfedges);
    network.halfedges.clear();
    std::vector<std::vector<int>> expansion(coarse.size());
    std::map<int, int>            anchorVertices;
    auto                          vertex = [&](SurfacePoint point, int anchor) {
        if (anchor >= 0 && anchorVertices.contains(anchor))
            return anchorVertices.at(anchor);
        const int index = static_cast<int>(network.vertices.size());
        if (anchor >= 0) {
            point                  = FindAnchor(guides, anchor)->point;
            anchorVertices[anchor] = index;
        }
        network.vertices.push_back({point, anchor});
        return index;
    };
    for (size_t i = 0; i < coarse.size(); i += 2u) {
        const auto*      curve = FindSegment(guides, coarse[i].segmentId);
        std::vector<int> points;
        float            distance = 0.0f;
        const float      length   = PolylineLength(curve->renderPoints);
        for (size_t j = 0; j < curve->renderPoints.size(); ++j) {
            if (j)
                distance += Distance(curve->renderPoints[j - 1u], curve->renderPoints[j]);
            auto point  = SampleSurfaceControlFrame(curve->controls, length > 0.0f ? distance / length : 0.0f);
            point.world = curve->renderPoints[j];
            points.push_back(
                vertex(point, j == 0u ? curve->anchorA : (j + 1u == curve->renderPoints.size() ? curve->anchorB : -1)));
        }
        for (size_t j = 1; j < points.size(); ++j) {
            const int first = static_cast<int>(network.halfedges.size());
            auto      a = coarse[i], b = coarse[i + 1u];
            a.fromVertex = points[j - 1u];
            a.toVertex   = points[j];
            a.twin       = first + 1;
            b.fromVertex = points[j];
            b.toVertex   = points[j - 1u];
            b.twin       = first;
            a.fromAnchor = j == 1u ? curve->anchorA : -1;
            a.toAnchor   = j + 1u == points.size() ? curve->anchorB : -1;
            b.fromAnchor = a.toAnchor;
            b.toAnchor   = a.fromAnchor;
            a.corner     = a.corner && j + 1u == points.size();
            b.corner     = b.corner && j == 1u;
            network.halfedges.push_back(a);
            network.halfedges.push_back(b);
            expansion[i].push_back(first);
            expansion[i + 1u].push_back(first + 1);
        }
        std::reverse(expansion[i + 1u].begin(), expansion[i + 1u].end());
    }
    for (size_t i = 0; i < coarse.size(); ++i) {
        const auto& edges = expansion[i];
        for (size_t j = 0; j < edges.size(); ++j)
            network.halfedges[edges[j]].next =
                j + 1u < edges.size() ? edges[j + 1u] : expansion[coarse[i].next].front();
    }
    for (auto& chain : network.halfchains) {
        auto curves = std::move(chain.halfedges);
        chain.halfedges.clear();
        for (int index : curves)
            chain.halfedges.insert(chain.halfedges.end(), expansion[index].begin(), expansion[index].end());
    }
    return network;
}

bool FinalizeRetopoPatchFace(std::span<const Anchor> anchors, std::span<const Segment> segments, PatchFace& face) {
    return FinalizeGeometricCycleFace(anchors, segments, face);
}

std::vector<PatchFace> FindRetopoOpenPatchBoundaries(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                                     std::span<const AnchorSegmentOrder> anchorSegmentOrders,
                                                     std::span<const int>                boundaryAnchorIds) {
    const auto          network = BuildCurveHalfedges({anchors, segments, {}}, anchorSegmentOrders);
    const std::set<int> boundaryAnchors(boundaryAnchorIds.begin(), boundaryAnchorIds.end());
    std::map<std::pair<int, int>, PatchFace> closures;
    for (size_t start = 0; start < network.halfedges.size(); ++start) {
        if (!boundaryAnchors.contains(network.halfedges[start].fromAnchor))
            continue;
        std::vector<int> chainAnchors, chainSegments;
        std::set<int>    seen;
        int              at = static_cast<int>(start);
        while (at >= 0 && seen.insert(network.halfedges[at].fromAnchor).second) {
            const auto& h = network.halfedges[at];
            chainAnchors.push_back(h.fromAnchor);
            chainSegments.push_back(h.segmentId);
            if (boundaryAnchors.contains(h.toAnchor)) {
                if (h.toAnchor == network.halfedges[start].fromAnchor)
                    break;
                chainAnchors.push_back(h.toAnchor);
                const auto        frame = BuildProjectionFrame(anchors, chainAnchors);
                std::vector<Vec2> boundary;
                for (size_t i = 0; i < chainSegments.size(); ++i)
                    AppendProjectedSegmentBoundary(boundary, frame, *FindSegment(segments, chainSegments[i]),
                                                   chainAnchors[i]);
                float perimeter = 0.0f;
                for (size_t i = 0; i < boundary.size(); ++i)
                    perimeter += Distance(boundary[i], boundary[(i + 1u) % boundary.size()]);
                if (boundary.size() >= 3u && PolygonArea2D(boundary) > 1e-7f * perimeter * perimeter) {
                    const auto closing = std::pair{h.toAnchor, network.halfedges[start].fromAnchor};
                    PatchFace  face;
                    face.anchors  = chainAnchors;
                    face.segments = chainSegments;
                    closures.emplace(std::minmax(closing.first, closing.second), std::move(face));
                }
                break;
            }
            at = h.next;
        }
    }

    std::vector<PatchFace> result;
    result.reserve(closures.size());
    for (const auto& entry : closures)
        result.push_back(entry.second);
    return result;
}

std::vector<AnchorSegmentOrder> BuildRetopoAnchorSegmentOrders(std::span<const Anchor>             anchors,
                                                               std::span<const Segment>            segments,
                                                               std::span<const AnchorSegmentOrder> previousOrders) {
    const std::unordered_map<int, std::vector<int>> incident = BuildIncidentSegmentIds(anchors, segments);

    std::vector<int> anchorIds;
    anchorIds.reserve(incident.size());
    for (const auto& entry : incident)
        anchorIds.push_back(entry.first);
    std::sort(anchorIds.begin(), anchorIds.end());

    std::vector<AnchorSegmentOrder> orders;
    orders.reserve(anchorIds.size());
    for (int anchorId : anchorIds) {
        const auto foundIncident = incident.find(anchorId);
        if (foundIncident == incident.end())
            continue;
        AnchorSegmentOrder order;
        order.anchorId   = anchorId;
        order.segmentIds = RepairAnchorSegmentOrder(anchors, segments, anchorId, foundIncident->second,
                                                    FindAnchorSegmentOrder(previousOrders, anchorId));
        if (!order.segmentIds.empty())
            orders.push_back(std::move(order));
    }
    return orders;
}

std::vector<PatchFace> BuildRetopoPatchFaces(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                             std::span<const AnchorSegmentOrder> anchorSegmentOrders,
                                             std::span<const PatchFace> previousFaces, int& nextFaceId,
                                             bool includeThinCandidates) {
    struct PreviousFaceState {
        int  id              = -1;
        bool suppressed      = false;
        int  patternIndex    = 0;
        bool hasPoleTarget   = false;
        Vec3 poleTargetWorld = {0.0f, 0.0f, 0.0f};
    };

    std::map<std::vector<int>, PreviousFaceState> previousStates;
    for (const PatchFace& face : previousFaces) {
        previousStates[CanonicalCycle(face.segments)] = PreviousFaceState{
            face.id, face.suppressed, face.patternIndex, face.hasPoleTarget, face.poleTargetWorld};
    }

    auto findPreviousState = [&](const std::vector<int>& segs) -> const PreviousFaceState* {
        const auto key   = CanonicalCycle(segs);
        const auto found = previousStates.find(key);
        return found != previousStates.end() ? &found->second : nullptr;
    };

    std::vector<PatchFace> faces;
    faces.reserve(segments.size());
    std::set<std::vector<int>> emittedFaces;

    auto appendFace = [&](PatchFace face) {
        const std::vector<int> key = CanonicalCycle(face.segments);
        if (!emittedFaces.insert(key).second)
            return;
        if (const PreviousFaceState* previous = findPreviousState(face.segments)) {
            face.id              = previous->id;
            face.suppressed      = previous->suppressed;
            face.patternIndex    = previous->patternIndex;
            face.hasPoleTarget   = previous->hasPoleTarget;
            face.poleTargetWorld = previous->poleTargetWorld;
        } else {
            face.id         = nextFaceId++;
            face.suppressed = false;
        }
        faces.push_back(std::move(face));
    };

    const auto        network = BuildCurveHalfedges({anchors, segments, {}}, anchorSegmentOrders);
    std::vector<bool> visited(network.halfedges.size(), false);
    for (size_t first = 0; first < network.halfedges.size(); ++first) {
        if (visited[first])
            continue;
        std::vector<int> walk;
        int              at = static_cast<int>(first);
        while (at >= 0 && !visited[at]) {
            visited[at] = true;
            walk.push_back(at);
            at = network.halfedges[at].next;
        }
        if (at != static_cast<int>(first))
            continue;
        std::set<int> walked(walk.begin(), walk.end());
        std::erase_if(walk, [&](int edge) { return walked.contains(network.halfedges[edge].twin); });
        if (walk.empty())
            continue;
        for (size_t i = 0; i < walk.size(); ++i) {
            const auto& before = network.halfedges[walk[(i + walk.size() - 1u) % walk.size()]];
            if (before.toAnchor != network.halfedges[walk[i]].fromAnchor) {
                std::rotate(walk.begin(), walk.begin() + static_cast<std::ptrdiff_t>(i), walk.end());
                break;
            }
        }
        for (size_t begin = 0; begin < walk.size();) {
            PatchFace face;
            const int start = network.halfedges[walk[begin]].fromAnchor;
            size_t    end   = begin;
            do {
                const auto& h = network.halfedges[walk[end]];
                face.anchors.push_back(h.fromAnchor);
                face.segments.push_back(h.segmentId);
                ++end;
                if (h.toAnchor == start || end == walk.size() || h.toAnchor != network.halfedges[walk[end]].fromAnchor)
                    break;
            } while (true);
            const bool closed    = network.halfedges[walk[end - 1u]].toAnchor == start;
            const int  firstEdge = walk[begin];
            begin                = end;
            if (!closed || !HasUserSegment(segments, face.segments))
                continue;
            if (face.anchors.size() == 1u) {
                const float perimeter = FaceBoundaryLength(segments, face);
                face.area             = BoundarySignedArea(anchors, segments, face.anchors, face.segments) *
                                        (firstEdge % 2 == 0 ? 1.0f : -1.0f);
                if (face.area <=
                    ((includeThinCandidates ? 0.0f : 0.1f) / (4.0f * 3.14159265358979323846f)) * perimeter * perimeter)
                    continue;
                face.cornerIndices = {0u};
            } else if (!FinalizeGeometricCycleFace(anchors, segments, face, includeThinCandidates ? 0.0f : 0.1f))
                continue;
            appendFace(std::move(face));
        }
    }

    SortFacesById(faces);
    return faces;
}

std::vector<PatchFace> BuildRetopoPatchFaces(std::span<const Anchor> anchors, std::span<const Segment> segments,
                                             std::span<const PatchFace> previousFaces, int& nextFaceId) {
    const std::vector<AnchorSegmentOrder> anchorSegmentOrders = BuildRetopoAnchorSegmentOrders(anchors, segments, {});
    return BuildRetopoPatchFaces(anchors, segments, anchorSegmentOrders, previousFaces, nextFaceId);
}

} // namespace clay::retopo
