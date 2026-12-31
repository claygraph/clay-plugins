#include "tool/RetopoGeometry.h"

#include "tool/RetopoConstants.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <queue>

namespace clay::retopo {

std::vector<int> PartitionRetopoDivisions(int divisions, std::span<const float> lengths, std::string& error) {
    std::vector<int> result(lengths.size(), 0);
    if (!divisions || lengths.empty()) return result;
    if (divisions < 1 || divisions > 4096 || size_t(divisions) < lengths.size()) {
        error = "Explicit guide divisions are too low for the new junctions. Increase divisions or reset the guide to Auto.";
        return {};
    }
    if (std::any_of(lengths.begin(), lengths.end(), [](float length) { return !std::isfinite(length) || length < 0; })) {
        error = "Cannot distribute guide divisions over invalid span lengths.";
        return {};
    }
    const double total = std::accumulate(lengths.begin(), lengths.end(), 0.0);
    std::vector<double> desired(lengths.size());
    int allocated = 0;
    for (size_t i = 0; i < lengths.size(); ++i) {
        desired[i] = total > 0 ? double(divisions) * lengths[i] / total : double(divisions) / lengths.size();
        result[i] = std::max(1, int(std::floor(desired[i])));
        allocated += result[i];
    }
    const int step = allocated < divisions ? 1 : -1;
    std::priority_queue<std::pair<double, int>> choices;
    auto offer = [&](size_t i) {
        if (step > 0 || result[i] > 1) choices.emplace(step * (desired[i] - result[i]), -int(i));
    };
    for (size_t i = 0; i < lengths.size(); ++i) offer(i);
    while (allocated != divisions) {
        const size_t i = size_t(-choices.top().second);
        choices.pop();
        result[i] += step;
        allocated += step;
        offer(i);
    }
    return result;
}

float ScreenSegmentWorldParameter(const CameraState& camera, Vec3 a, Vec3 b, float screenT) {
    if (camera.projection != CameraProjection::Perspective)
        return screenT;
    const Vec3 forward = (camera.target - camera.position).Normalized();
    const float depthA = (a - camera.position).Dot(forward);
    const float depthB = (b - camera.position).Dot(forward);
    const float denominator = (1.0f - screenT) * depthB + screenT * depthA;
    return denominator > 0.0f ? std::clamp(screenT * depthA / denominator, 0.0f, 1.0f) : screenT;
}

float RetopoClamp01(float value) {
    return std::clamp(value, 0.0f, 1.0f);
}

bool HasUsableNormal(const SurfacePoint& point) {
    return point.hasNormal && point.normal.LengthSq() > 1.0e-12f;
}

Anchor* FindAnchor(std::span<Anchor> anchors, int id) {
    for (Anchor& anchor : anchors) {
        if (anchor.id == id)
            return &anchor;
    }
    return nullptr;
}

const Anchor* FindAnchor(std::span<const Anchor> anchors, int id) {
    for (const Anchor& anchor : anchors) {
        if (anchor.id == id)
            return &anchor;
    }
    return nullptr;
}

Segment* FindSegment(std::span<Segment> segments, int id) {
    for (Segment& segment : segments) {
        if (segment.id == id)
            return &segment;
    }
    return nullptr;
}

const Segment* FindSegment(std::span<const Segment> segments, int id) {
    for (const Segment& segment : segments) {
        if (segment.id == id)
            return &segment;
    }
    return nullptr;
}

const Anchor* FindAnchor(MeshingGuideView guides, int id) {
    return FindAnchor(guides.anchors, id);
}

const Segment* FindSegment(MeshingGuideView guides, int id) {
    return FindSegment(guides.segments, id);
}

float DistancePointSegment2D(Vec2 point, Vec2 a, Vec2 b, float* outT) {
    const Vec2 ab = b - a;
    const float denom = ab.LengthSq();
    if (denom <= 1.0e-8f) {
        if (outT)
            *outT = 0.0f;
        return Distance(point, a);
    }
    const float t = RetopoClamp01((point - a).Dot(ab) / denom);
    if (outT)
        *outT = t;
    return Distance(point, a + ab * t);
}

float DistancePointSegment3D(Vec3 point, Vec3 a, Vec3 b) {
    const Vec3 ab = b - a;
    const float denom = ab.LengthSq();
    if (denom <= 1.0e-12f)
        return Distance(point, a);
    const float t = RetopoClamp01((point - a).Dot(ab) / denom);
    return Distance(point, a + ab * t);
}

bool IntersectSegments2D(Vec2 a,
                         Vec2 b,
                         Vec2 c,
                         Vec2 d,
                         float& outAB,
                         float& outCD) {
    const Vec2 r = b - a;
    const Vec2 s = d - c;
    const float denom = Cross2D(r, s);
    if (std::fabs(denom) <= 1.0e-5f)
        return false;

    const Vec2 ca = c - a;
    const float t = Cross2D(ca, s) / denom;
    const float u = Cross2D(ca, r) / denom;
    if (t < kIntersectionEndpointPad || t > 1.0f - kIntersectionEndpointPad ||
        u < kIntersectionEndpointPad || u > 1.0f - kIntersectionEndpointPad) {
        return false;
    }

    outAB = t;
    outCD = u;
    return true;
}

Vec3 HermitePoint(Vec3 p0, Vec3 tangent0, Vec3 p1, Vec3 tangent1, float t) {
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float h00 = 2.0f * t3 - 3.0f * t2 + 1.0f;
    const float h10 = t3 - 2.0f * t2 + t;
    const float h01 = -2.0f * t3 + 3.0f * t2;
    const float h11 = t3 - t2;
    return p0 * h00 + tangent0 * h10 + p1 * h01 + tangent1 * h11;
}

Vec3 ClampCurveTangentToChord(Vec3 tangent, Vec3 chord) {
    const float chordLenSq = chord.LengthSq();
    if (chordLenSq <= 1.0e-12f)
        return {};

    const float chordLen = std::sqrt(chordLenSq);
    const Vec3 chordDir = chord / chordLen;
    float along = tangent.Dot(chordDir);
    Vec3 lateral = tangent - chordDir * along;

    along = std::clamp(along, 0.0f, chordLen * 0.7f);

    const float maxLateral = chordLen * 0.35f;
    const float lateralLenSq = lateral.LengthSq();
    if (lateralLenSq > maxLateral * maxLateral)
        lateral *= maxLateral / std::sqrt(lateralLenSq);

    return chordDir * along + lateral;
}

size_t NearestInteriorControlIndex(size_t count, float t) {
    if (count < 3u)
        return 0u;

    const float scaled = RetopoClamp01(t) * static_cast<float>(count - 1u);
    const size_t index = static_cast<size_t>(std::round(scaled));
    return std::clamp(index, size_t{1u}, count - 2u);
}

float PolylineLength(const std::vector<Vec3>& points) {
    float length = 0.0f;
    for (size_t i = 1u; i < points.size(); ++i)
        length += Distance(points[i - 1u], points[i]);
    return length;
}

Vec3 SamplePolylinePoint(const std::vector<Vec3>& points, float t) {
    if (points.empty())
        return {};
    if (points.size() == 1u)
        return points.front();

    const float target = RetopoClamp01(t) * PolylineLength(points);
    float walked = 0.0f;
    for (size_t i = 0; i + 1u < points.size(); ++i) {
        const Vec3 a = points[i];
        const Vec3 b = points[i + 1u];
        const float segmentLength = Distance(a, b);
        if (segmentLength <= kMinSegmentLength)
            continue;
        if (walked + segmentLength >= target) {
            const float localT =
                RetopoClamp01((target - walked) / segmentLength);
            return Lerp(a, b, localT);
        }
        walked += segmentLength;
    }
    return points.back();
}

namespace {

float BeamNudgeSideWeight(float u) {
    const float t = RetopoClamp01(u);
    return 1.5f * t - 0.5f * t * t * t;
}

} // namespace

float BeamNudgeWeight(float t, float centerT) {
    const float center = std::clamp(centerT, 0.05f, 0.95f);
    if (t <= center)
        return BeamNudgeSideWeight(t / center);
    return BeamNudgeSideWeight((1.0f - t) / (1.0f - center));
}

SurfacePoint LerpSurfacePoint(const SurfacePoint& a,
                              const SurfacePoint& b,
                              float t) {
    SurfacePoint result;
    result.world = Lerp(a.world, b.world, t);
    const bool normalA = HasUsableNormal(a);
    const bool normalB = HasUsableNormal(b);
    result.hasNormal = normalA || normalB;
    result.normal = result.hasNormal
        ? NormalizeOr(Lerp(normalA ? a.normal : Vec3{}, normalB ? b.normal : Vec3{}, t),
                      normalA ? a.normal : b.normal, Vec3{})
        : Vec3{};
    result.objectId = t < 0.5f ? a.objectId : b.objectId;
    result.faceId = t < 0.5f ? a.faceId : b.faceId;
    if (t <= 1.0e-5f) {
        result.boundaryVertex = a.boundaryVertex;
    } else if (t >= 1.0f - 1.0e-5f) {
        result.boundaryVertex = b.boundaryVertex;
    }
    if (a.boundaryEdge.IsValid() &&
        a.boundaryEdge.value == b.boundaryEdge.value) {
        result.boundaryEdge = a.boundaryEdge;
        result.boundaryEdgeT =
            a.boundaryEdgeT + (b.boundaryEdgeT - a.boundaryEdgeT) * t;
    } else {
        const SurfacePoint& source = t < 0.5f ? a : b;
        result.boundaryEdge = source.boundaryEdge;
        result.boundaryEdgeT = source.boundaryEdgeT;
    }
    return result;
}

SurfacePoint SampleSurfaceControlFrame(
    const std::vector<SurfacePoint>& controls,
    float t) {
    if (controls.empty())
        return {};
    if (controls.size() == 1u)
        return controls.front();

    double length = 0.0;
    for (size_t i = 1; i < controls.size(); ++i)
        length += Distance(controls[i - 1].world, controls[i].world);
    if (length <= 1.0e-12) return controls.front();
    const double target = RetopoClamp01(t) * length;
    double previous = 0.0;
    for (size_t i = 1; i < controls.size(); ++i) {
        const double span = Distance(controls[i - 1].world, controls[i].world);
        if (span > 1.0e-12 && target <= previous + span)
            return LerpSurfacePoint(controls[i - 1], controls[i], static_cast<float>((target - previous) / span));
        previous += span;
    }
    return controls.back();
}

SurfacePoint SampleSurfaceControls(
    const std::vector<SurfacePoint>& controls,
    const std::vector<Vec3>& renderPoints,
    float t) {
    SurfacePoint point = SampleSurfaceControlFrame(controls, t);
    point.world = SamplePolylinePoint(renderPoints, t);
    return point;
}

std::optional<int> FixedBoundaryDivisionCount(const Segment& segment) {
    if (!segment.boundary ||
        !segment.patchGraph ||
        segment.controls.size() < 2u) {
        return std::nullopt;
    }

    const bool allControlsPinned =
        std::all_of(segment.controls.begin(),
                    segment.controls.end(),
                    [](const SurfacePoint& point) {
                        return point.boundaryVertex.IsValid();
                    });
    if (!allControlsPinned)
        return std::nullopt;

    return std::max(1, static_cast<int>(segment.controls.size()) - 1);
}

SurfacePoint SampleSegmentRenderPoint(const Segment& segment, float t) {
    if (segment.renderPoints.size() < 2u)
        return SampleSegmentSurfacePoint(segment, t);
    const float coordinate = RetopoClamp01(t) * static_cast<float>(segment.renderPoints.size() - 1u);
    const size_t index = std::min(segment.renderPoints.size() - 2u,
        static_cast<size_t>(std::floor(coordinate)));
    const float fraction = coordinate - static_cast<float>(index);
    float distance = 0.0f;
    for (size_t i = 0; i < index; ++i)
        distance += Distance(segment.renderPoints[i], segment.renderPoints[i + 1u]);
    distance += fraction * Distance(segment.renderPoints[index], segment.renderPoints[index + 1u]);
    const float length = PolylineLength(segment.renderPoints);
    auto point = SampleSurfaceControlFrame(segment.controls, length > 0.0f ? distance / length : 0.0f);
    point.world = Lerp(segment.renderPoints[index], segment.renderPoints[index + 1u], fraction);
    return point;
}

SurfacePoint SampleSegmentSurfacePoint(const Segment& segment, float t) {
    return SampleSurfaceControls(segment.controls, segment.renderPoints, t);
}

SurfacePoint ResolveAnchorSurfacePoint(MeshingGuideView guides,
                                       const Anchor& anchor) {
    if (HasUsableNormal(anchor.point))
        return anchor.point;

    for (const Segment& segment : guides.segments) {
        if (segment.anchorA == anchor.id) {
            SurfacePoint point = SampleSegmentSurfacePoint(segment, 0.0f);
            if (HasUsableNormal(point)) {
                point.world = anchor.point.world;
                return point;
            }
        }
        if (segment.anchorB == anchor.id) {
            SurfacePoint point = SampleSegmentSurfacePoint(segment, 1.0f);
            if (HasUsableNormal(point)) {
                point.world = anchor.point.world;
                return point;
            }
        }
    }

    return anchor.point;
}

std::optional<Vec3> PatchFaceCentroid(MeshingGuideView guides,
                                      const PatchFace& face) {
    Vec3 center{0.0f, 0.0f, 0.0f};
    int count = 0;
    for (int segmentId : face.segments) {
        const Segment* segment = FindSegment(guides, segmentId);
        if (!segment)
            continue;
        for (Vec3 point : segment->renderPoints) {
            center += point;
            ++count;
        }
    }
    if (count > 0)
        return center * (1.0f / static_cast<float>(count));

    for (int anchorId : face.anchors) {
        const Anchor* anchor = FindAnchor(guides, anchorId);
        if (!anchor)
            continue;
        center += ResolveAnchorSurfacePoint(guides, *anchor).world;
        ++count;
    }
    if (count == 0)
        return std::nullopt;
    return center * (1.0f / static_cast<float>(count));
}

bool SurfacePointNear(const SurfacePoint& a,
                      const SurfacePoint& b,
                      float epsilon) {
    return DistanceSq(a.world, b.world) <= epsilon * epsilon;
}

bool ControlsHaveExtentFromStart(const std::vector<SurfacePoint>& controls,
                                 float minDistance) {
    if (controls.size() < 3u)
        return false;

    const Vec3 start = controls.front().world;
    const float minDistanceSq = minDistance * minDistance;
    for (const SurfacePoint& control : controls) {
        if (DistanceSq(control.world, start) >= minDistanceSq)
            return true;
    }
    return false;
}

bool StrokeSampleIsPinned(const StrokeSample& sample) {
    return sample.snapAnchor >= 0 ||
           sample.snapSegment >= 0 ||
           sample.intersection ||
           sample.symmetryLine;
}

float StrokeTurnDegrees(const std::vector<StrokeSample>& samples,
                        size_t index) {
    if (index == 0u || index + 1u >= samples.size())
        return 0.0f;

    Vec3 prev = samples[index].point.world - samples[index - 1u].point.world;
    Vec3 next = samples[index + 1u].point.world - samples[index].point.world;
    if (prev.LengthSq() <= 1.0e-8f || next.LengthSq() <= 1.0e-8f)
        return 0.0f;

    prev = prev.Normalized();
    next = next.Normalized();
    const float dot = std::clamp(prev.Dot(next), -1.0f, 1.0f);
    return std::acos(dot) * 180.0f / kPi;
}

bool SegmentRenderable(const Segment& segment) {
    return segment.anchorA >= 0 &&
           segment.anchorB >= 0 &&
           segment.renderPoints.size() >= 2u;
}

} // namespace clay::retopo
