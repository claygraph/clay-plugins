#include "CurveMath.h"

#include <bit>
#include <iomanip>
#include <sstream>

namespace clay::curves {
namespace {

constexpr int kPolylineSubdivisions = 32;
constexpr int kCubicArcSubdivisionsPerSegment = 32;

bool CountsCoverPointCount(const std::vector<int32_t>& counts, size_t pointCount) noexcept {
    if (counts.empty())
        return pointCount == 0u;
    size_t total = 0u;
    for (int32_t c : counts) {
        if (c <= 0)
            return false;
        total += static_cast<size_t>(c);
    }
    return total == pointCount;
}

std::vector<int32_t> EffectiveCounts(const std::vector<int32_t>& counts, size_t pointCount) {
    if (CountsCoverPointCount(counts, pointCount))
        return counts;
    return pointCount > 0u ? std::vector<int32_t>{static_cast<int32_t>(pointCount)}
                           : std::vector<int32_t>{};
}

BasisCurveType NumericBasis(InterpolationType type) noexcept {
    switch (type) {
        case InterpolationType::Linear: return BasisCurveType::Linear;
        case InterpolationType::CatmullRom: return BasisCurveType::CatmullRom;
        case InterpolationType::NativeBezier: return BasisCurveType::Bezier;
        case InterpolationType::NativeBspline: return BasisCurveType::Bspline;
    }
    return BasisCurveType::Linear;
}

class StableHash64 {
public:
    void Bytes(const void* data, size_t size) noexcept {
        const auto* bytes = static_cast<const unsigned char*>(data);
        for (size_t i = 0; i < size; ++i) {
            value_ ^= static_cast<uint64_t>(bytes[i]);
            value_ *= 1099511628211ull;
        }
    }

    template <typename T>
    void Scalar(const T& value) noexcept {
        Bytes(&value, sizeof(value));
    }

    void Float(float value) noexcept {
        if (value == 0.0f)
            value = 0.0f;
        const uint32_t bits = std::bit_cast<uint32_t>(value);
        Scalar(bits);
    }

    std::string Hex() const {
        std::ostringstream oss;
        oss << std::hex << std::setfill('0') << std::setw(16) << value_;
        return oss.str();
    }

private:
    uint64_t value_ = 1469598103934665603ull;
};

float RailTolerance(std::span<const Vec3> points) noexcept {
    if (points.empty())
        return std::numeric_limits<float>::epsilon();
    Vec3 lo = points.front();
    Vec3 hi = points.front();
    float maxAbs = 0.0f;
    for (const Vec3 p : points) {
        lo.x = std::min(lo.x, p.x);
        lo.y = std::min(lo.y, p.y);
        lo.z = std::min(lo.z, p.z);
        hi.x = std::max(hi.x, p.x);
        hi.y = std::max(hi.y, p.y);
        hi.z = std::max(hi.z, p.z);
        maxAbs = std::max({maxAbs, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    }
    const float extent = (hi - lo).Length();
    const float scale = std::max({extent, maxAbs, std::numeric_limits<float>::min()});
    return std::max(scale * std::numeric_limits<float>::epsilon() * 32.0f,
                    std::numeric_limits<float>::denorm_min() * 1024.0f);
}

struct ArcTable {
    std::vector<float> parameters;
    std::vector<Vec3> points;
    std::vector<float> distances;
    float totalLength = 0.0f;
};

ArcTable BuildArcTable(std::span<const Vec3> points,
                       InterpolationType interpolation,
                       bool closed) {
    ArcTable table;
    const size_t segmentCount = interpolation == InterpolationType::NativeBezier
        ? (closed ? points.size() / 3u : (points.size() - 1u) / 3u)
        : (closed ? points.size() : points.size() - 1u);
    const size_t subdivisions = interpolation == InterpolationType::Linear
        ? 1u : static_cast<size_t>(kCubicArcSubdivisionsPerSegment);
    const size_t steps = segmentCount * subdivisions;
    const BasisCurveType basis = NumericBasis(interpolation);
    table.parameters.reserve(steps + 1u);
    table.points.reserve(steps + 1u);
    table.distances.reserve(steps + 1u);
    for (size_t step = 0; step <= steps; ++step) {
        const float parameter = static_cast<float>(step) / static_cast<float>(steps);
        const Vec3 point = interpolation == InterpolationType::Linear
            ? points[step % points.size()]
            : EvaluateBasisCurve(points, basis, closed, false, {}, parameter, false);
        if (!table.points.empty())
            table.totalLength += clay::ext::Distance(point, table.points.back());
        table.parameters.push_back(parameter);
        table.points.push_back(point);
        table.distances.push_back(table.totalLength);
    }
    return table;
}

float ParameterAtDistance(const ArcTable& table, float distance) noexcept {
    if (table.distances.size() < 2u || table.totalLength <= 0.0f)
        return 0.0f;
    if (distance <= 0.0f)
        return 0.0f;
    if (distance >= table.totalLength)
        return 1.0f;
    const auto upper = std::upper_bound(table.distances.begin(), table.distances.end(), distance);
    const size_t upperIdx = static_cast<size_t>(std::distance(table.distances.begin(), upper));
    const size_t lowerIdx = upperIdx - 1u;
    const float lowerDist = table.distances[lowerIdx];
    const float span = table.distances[upperIdx] - lowerDist;
    const float alpha = span > 0.0f ? (distance - lowerDist) / span : 0.0f;
    return table.parameters[lowerIdx] + (table.parameters[upperIdx] - table.parameters[lowerIdx]) * alpha;
}

void AddDiag(CurveRailSampleOutput& out, std::string code, std::string path, std::string message) {
    out.diagnostics.push_back({std::move(code), std::move(path), std::move(message)});
}

} // namespace

int BasisCurveSegmentCount(BasisCurveType basis, size_t count, bool closed, bool pinned) noexcept {
    const int n = static_cast<int>(count);
    if (n < 2) return 0;
    if (basis == BasisCurveType::Bezier) return closed ? n / 3 : (n - 1) / 3;
    if (basis == BasisCurveType::Bspline && !closed && !pinned) return std::max(0, n - 3);
    return closed ? n : n - 1;
}

Vec3 EvaluateBasisCurve(std::span<const Vec3> points,
                        BasisCurveType basis,
                        bool closed,
                        bool pinned,
                        std::span<const Vec3> guides,
                        float t,
                        bool tangent) noexcept {
    const int n = static_cast<int>(points.size());
    if (n == 0) return {};
    const int segments = BasisCurveSegmentCount(basis, points.size(), closed, pinned);
    if (segments == 0) return tangent ? Vec3{0.0f, 0.0f, 1.0f} : points[0];
    const float scaled = std::clamp(t, 0.0f, 1.0f) * static_cast<float>(segments);
    const int segment = std::min(static_cast<int>(scaled), segments - 1);
    const float u = scaled - static_cast<float>(segment);
    const float u2 = u * u;
    const float u3 = u2 * u;

    const auto point = [&](int index) noexcept -> Vec3 {
        if (closed) return points[static_cast<size_t>((index % n + n) % n)];
        if (index < 0) {
            if (pinned) return points[0] * 2.0f - points[1];
            return guides.size() == 2u ? guides[0] : points[0];
        }
        if (index >= n) {
            if (pinned) return points[static_cast<size_t>(n - 1)] * 2.0f - points[static_cast<size_t>(n - 2)];
            return guides.size() == 2u ? guides[1] : points[static_cast<size_t>(n - 1)];
        }
        return points[static_cast<size_t>(index)];
    };

    if (basis == BasisCurveType::Linear) {
        const Vec3 a = point(segment);
        const Vec3 b = point(segment + 1);
        return tangent ? (b - a).Normalized() : clay::ext::Lerp(a, b, u);
    }
    if (basis == BasisCurveType::CatmullRom) {
        const Vec3 a = point(segment);
        const Vec3 b = point(segment + 1);
        const Vec3 m0 = (b - point(segment - 1)) * 0.5f;
        const Vec3 m1 = (point(segment + 2) - a) * 0.5f;
        if (tangent) {
            return (a * (6.0f * u2 - 6.0f * u) +
                    m0 * (3.0f * u2 - 4.0f * u + 1.0f) +
                    b * (-6.0f * u2 + 6.0f * u) +
                    m1 * (3.0f * u2 - 2.0f * u)).Normalized();
        }
        return a * (2.0f * u3 - 3.0f * u2 + 1.0f) +
               m0 * (u3 - 2.0f * u2 + u) +
               b * (-2.0f * u3 + 3.0f * u2) +
               m1 * (u3 - u2);
    }
    if (basis == BasisCurveType::Bezier) {
        const int start = segment * 3;
        const Vec3 a = point(start);
        const Vec3 b = point(start + 1);
        const Vec3 c = point(start + 2);
        const Vec3 d = point(start + 3);
        const float v = 1.0f - u;
        if (tangent) {
            return ((b - a) * (3.0f * v * v) +
                    (c - b) * (6.0f * v * u) +
                    (d - c) * (3.0f * u2)).Normalized();
        }
        return a * (v * v * v) + b * (3.0f * v * v * u) + c * (3.0f * v * u2) + d * u3;
    }
    const int start = segment - (pinned ? 1 : 0);
    const Vec3 a = point(start);
    const Vec3 b = point(start + 1);
    const Vec3 c = point(start + 2);
    const Vec3 d = point(start + 3);
    if (tangent) {
        return (a * (-3.0f + 6.0f * u - 3.0f * u2) +
                b * (-12.0f * u + 9.0f * u2) +
                c * (3.0f + 6.0f * u - 9.0f * u2) +
                d * (3.0f * u2)).Normalized();
    }
    return (a * (1.0f - 3.0f * u + 3.0f * u2 - u3) +
            b * (4.0f - 6.0f * u2 + 3.0f * u3) +
            c * (1.0f + 3.0f * u + 3.0f * u2 - 3.0f * u3) +
            d * u3) / 6.0f;
}

bool CurveStateData::HasManagedInterpolation() const noexcept {
    if (interpolation == InterpolationType::Linear)
        return true;
    if (interpolation != InterpolationType::CatmullRom || pinned)
        return false;
    if (closed || endpointGuides.empty())
        return true;
    const bool hasCounts = CountsCoverPointCount(curveVertexCounts, controlPoints.size());
    const size_t splineCount = hasCounts ? curveVertexCounts.size() : (controlPoints.empty() ? 0u : 1u);
    size_t offset = 0u;
    for (size_t i = 0; i < splineCount; ++i) {
        const size_t count = hasCounts ? static_cast<size_t>(curveVertexCounts[i]) : controlPoints.size();
        if (i < endpointGuides.size() && count > 0u &&
            (endpointGuides[i][0] != controlPoints[offset] ||
             endpointGuides[i][1] != controlPoints[offset + count - 1u])) {
            return false;
        }
        offset += count;
    }
    return true;
}

bool CurveStateData::HasEditableControlPoints() const noexcept {
    if (HasManagedInterpolation()) {
        const int minimum = closed ? 3 : 2;
        if (curveVertexCounts.empty())
            return ControlPointCount() >= minimum;
        return std::all_of(curveVertexCounts.begin(), curveVertexCounts.end(),
                           [&](int32_t n) { return n >= minimum; });
    }
    if (interpolation != InterpolationType::NativeBezier || pinned)
        return false;
    const auto valid = [&](int32_t n) {
        return closed ? (n >= 3 && n % 3 == 0) : (n >= 4 && n % 3 == 1);
    };
    if (curveVertexCounts.empty())
        return valid(static_cast<int32_t>(ControlPointCount()));
    for (int32_t n : curveVertexCounts) {
        if (!valid(n))
            return false;
    }
    return true;
}

bool CurveStateData::HasInvertibleTransform() const noexcept {
    const float det = Upper3x3Determinant(worldTransform);
    return std::isfinite(det) && std::fabs(det) > 1e-10f;
}

int CurveStateData::SegmentCount(size_t count) const noexcept {
    return BasisCurveSegmentCount(NumericBasis(interpolation), count, closed, pinned);
}

Vec3 CurveStateData::EvalSpline(std::span<const Vec3> points,
                                size_t splineIndex,
                                float t,
                                bool tangent) const noexcept {
    std::span<const Vec3> guides;
    if (splineIndex < endpointGuides.size())
        guides = std::span<const Vec3>(endpointGuides[splineIndex].data(), 2u);
    return EvaluateBasisCurve(points, NumericBasis(interpolation), closed, pinned, guides, t, tangent);
}

Vec3 CurveStateData::EvalLocal(float t) const noexcept {
    const size_t count = curveVertexCounts.empty()
        ? controlPoints.size()
        : std::min(controlPoints.size(), static_cast<size_t>(std::max(0, curveVertexCounts.front())));
    return EvalSpline(std::span<const Vec3>(controlPoints).first(count), 0u, t, false);
}

Vec3 CurveStateData::EvalLocalTangent(float t) const noexcept {
    const size_t count = curveVertexCounts.empty()
        ? controlPoints.size()
        : std::min(controlPoints.size(), static_cast<size_t>(std::max(0, curveVertexCounts.front())));
    return EvalSpline(std::span<const Vec3>(controlPoints).first(count), 0u, t, true);
}

Vec3 CurveStateData::EvaluatePosition(float t) const noexcept {
    return worldTransform.TransformPoint(EvalLocal(t));
}

Vec3 CurveStateData::EvaluateTangent(float t) const noexcept {
    return worldTransform.TransformVector(EvalLocalTangent(t)).Normalized();
}

float CurveStateData::TotalLength(int samplesPerSegment) const noexcept {
    if (controlPoints.size() < 2u) return 0.0f;
    const int segments = closed ? static_cast<int>(controlPoints.size())
                                : static_cast<int>(controlPoints.size()) - 1;
    const int totalSamples = std::max(1, segments * std::max(1, samplesPerSegment));
    float len = 0.0f;
    Vec3 prev = EvalLocal(0.0f);
    for (int i = 1; i <= totalSamples; ++i) {
        const float ti = static_cast<float>(i) / static_cast<float>(totalSamples);
        const Vec3 cur = EvalLocal(ti);
        len += (cur - prev).Length();
        prev = cur;
    }
    return len;
}

float CurveStateData::ParameterToDistance(float t, int samplesPerSegment) const noexcept {
    if (controlPoints.size() < 2u) return 0.0f;
    const int segments = closed ? static_cast<int>(controlPoints.size())
                                : static_cast<int>(controlPoints.size()) - 1;
    const int totalSamples = std::max(1, segments * std::max(1, samplesPerSegment));
    float len = 0.0f;
    const float tTarget = std::clamp(t, 0.0f, 1.0f);
    Vec3 prev = EvalLocal(0.0f);
    for (int i = 1; i <= totalSamples; ++i) {
        const float ti = static_cast<float>(i) / static_cast<float>(totalSamples);
        const Vec3 cur = EvalLocal(ti);
        if (ti > tTarget) {
            const float tPrev = static_cast<float>(i - 1) / static_cast<float>(totalSamples);
            const float frac = (tTarget - tPrev) / (ti - tPrev);
            const Vec3 exact = clay::ext::Lerp(prev, cur, frac);
            len += (exact - prev).Length();
            return len;
        }
        len += (cur - prev).Length();
        prev = cur;
    }
    return len;
}

float CurveStateData::DistanceToParameter(float distance, int samplesPerSegment) const noexcept {
    if (controlPoints.size() < 2u) return 0.0f;
    const float total = TotalLength(samplesPerSegment);
    if (total < 1e-8f) return 0.0f;
    const int segments = closed ? static_cast<int>(controlPoints.size())
                                : static_cast<int>(controlPoints.size()) - 1;
    const int totalSamples = std::max(1, segments * std::max(1, samplesPerSegment));
    float accumulated = 0.0f;
    Vec3 prev = EvalLocal(0.0f);
    for (int i = 1; i <= totalSamples; ++i) {
        const float ti = static_cast<float>(i) / static_cast<float>(totalSamples);
        const Vec3 cur = EvalLocal(ti);
        const float segLen = (cur - prev).Length();
        if (accumulated + segLen >= distance) {
            const float tPrev = static_cast<float>(i - 1) / static_cast<float>(totalSamples);
            const float frac = segLen > 1e-8f ? (distance - accumulated) / segLen : 0.0f;
            return tPrev + frac * (ti - tPrev);
        }
        accumulated += segLen;
        prev = cur;
    }
    return 1.0f;
}

void CurveStateData::BuildLocalPolyline(std::vector<Vec3>& outPoints,
                                        std::vector<int32_t>* outCounts) const {
    outPoints.clear();
    if (outCounts) outCounts->clear();
    const auto counts = EffectiveCounts(curveVertexCounts, controlPoints.size());
    size_t offset = 0u;
    for (size_t spline = 0; spline < counts.size(); ++spline) {
        const size_t count = static_cast<size_t>(counts[spline]);
        const auto pts = std::span<const Vec3>(controlPoints).subspan(offset, count);
        const size_t start = outPoints.size();
        const int samples = SegmentCount(count) *
            (interpolation == InterpolationType::Linear ? 1 : kPolylineSubdivisions);
        if (samples == 0) {
            outPoints.push_back(pts[0]);
        } else {
            for (int i = 0; i <= samples; ++i) {
                outPoints.push_back(EvalSpline(pts, spline, static_cast<float>(i) / static_cast<float>(samples), false));
            }
        }
        if (outCounts)
            outCounts->push_back(static_cast<int32_t>(outPoints.size() - start));
        offset += count;
    }
}

float CurveStateData::NearestPolylineParameter(Vec3 worldPosition) const {
    std::vector<Vec3> poly;
    std::vector<int32_t> polyCounts;
    BuildLocalPolyline(poly, &polyCounts);
    const size_t count = polyCounts.empty() ? poly.size()
                                            : static_cast<size_t>(std::max(0, polyCounts.front()));
    if (count < 2u) return 0.0f;
    float best = std::numeric_limits<float>::max();
    float parameter = 0.0f;
    Vec3 a = worldTransform.TransformPoint(poly[0]);
    for (size_t i = 1; i < count; ++i) {
        const Vec3 b = worldTransform.TransformPoint(poly[i]);
        const Vec3 span = b - a;
        const float u = span.LengthSq() > 1e-12f
            ? std::clamp((worldPosition - a).Dot(span) / span.LengthSq(), 0.0f, 1.0f)
            : 0.0f;
        const float dist = (clay::ext::Lerp(a, b, u) - worldPosition).LengthSq();
        if (dist < best) {
            best = dist;
            parameter = (static_cast<float>(i - 1u) + u) / static_cast<float>(count - 1u);
        }
        a = b;
    }
    return parameter;
}

std::string CurveStateData::ComputeStateRevision() const {
    StableHash64 hash;
    const uint8_t interpByte = static_cast<uint8_t>(interpolation);
    const uint8_t closedByte = closed ? 1u : 0u;
    const uint8_t pinnedByte = pinned ? 1u : 0u;
    const uint64_t ptCount = static_cast<uint64_t>(controlPoints.size());
    const uint64_t cntCount = static_cast<uint64_t>(curveVertexCounts.size());
    hash.Scalar(interpByte);
    hash.Scalar(closedByte);
    hash.Scalar(pinnedByte);
    hash.Scalar(ptCount);
    for (const Vec3& p : controlPoints) {
        hash.Float(p.x);
        hash.Float(p.y);
        hash.Float(p.z);
    }
    hash.Scalar(cntCount);
    for (int32_t c : curveVertexCounts)
        hash.Scalar(c);
    for (const auto& g : endpointGuides) {
        hash.Float(g[0].x); hash.Float(g[0].y); hash.Float(g[0].z);
        hash.Float(g[1].x); hash.Float(g[1].y); hash.Float(g[1].z);
    }
    for (float f : worldTransform.m)
        hash.Float(f);
    return hash.Hex();
}

void HydrateCurveFromBasisCurves(const clay::ext::BasisCurvesData& raw, CurveStateData& out) {
    out.controlPoints.clear();
    out.curveVertexCounts.clear();
    out.endpointGuides.clear();

    if (raw.curveType == CLAY_CURVE_TYPE_LINEAR) {
        out.interpolation = InterpolationType::Linear;
    } else if (raw.basis == CLAY_CURVE_BASIS_BEZIER) {
        out.interpolation = InterpolationType::NativeBezier;
    } else if (raw.basis == CLAY_CURVE_BASIS_BSPLINE) {
        out.interpolation = InterpolationType::NativeBspline;
    } else {
        out.interpolation = InterpolationType::CatmullRom;
    }
    out.closed = (raw.wrap == CLAY_CURVE_WRAP_PERIODIC);
    out.pinned = (raw.wrap == CLAY_CURVE_WRAP_PINNED);

    size_t offset = 0u;
    for (int32_t count : raw.curveVertexCounts) {
        if (count <= 0 || static_cast<size_t>(count) > raw.points.size() - offset)
            break;
        const bool guides = out.interpolation == InterpolationType::CatmullRom &&
                            !out.closed && !out.pinned && count >= 4;
        if (guides) {
            const Vec3& a = raw.points[offset];
            const Vec3& b = raw.points[offset + static_cast<size_t>(count) - 1u];
            out.endpointGuides.push_back({a, b});
        }
        const int32_t start = guides ? 1 : 0;
        const int32_t end = count - (guides ? 1 : 0);
        for (int32_t i = start; i < end; ++i) {
            out.controlPoints.push_back(raw.points[offset + static_cast<size_t>(i)]);
        }
        out.curveVertexCounts.push_back(count - (guides ? 2 : 0));
        offset += static_cast<size_t>(count);
    }
}

void FlushCurveToBasisCurves(const CurveStateData& curve, clay::ext::BasisCurvesData& out) {
    out = {};
    const auto counts = EffectiveCounts(curve.curveVertexCounts, curve.controlPoints.size());
    const bool guides = curve.interpolation == InterpolationType::CatmullRom &&
                        !curve.closed && !curve.pinned;
    const auto append = [&](Vec3 p) { out.points.push_back(p); };
    size_t offset = 0u;
    for (size_t spline = 0; spline < counts.size(); ++spline) {
        const size_t count = static_cast<size_t>(counts[spline]);
        if (count == 0u)
            continue;
        if (guides) {
            append(spline < curve.endpointGuides.size()
                       ? curve.endpointGuides[spline][0]
                       : curve.controlPoints[offset]);
        }
        for (size_t i = 0; i < count; ++i)
            append(curve.controlPoints[offset + i]);
        if (guides) {
            append(spline < curve.endpointGuides.size()
                       ? curve.endpointGuides[spline][1]
                       : curve.controlPoints[offset + count - 1u]);
        }
        out.curveVertexCounts.push_back(static_cast<int32_t>(count) + (guides ? 2 : 0));
        offset += count;
    }

    if (curve.interpolation == InterpolationType::Linear) {
        out.curveType = CLAY_CURVE_TYPE_LINEAR;
        out.basis = CLAY_CURVE_BASIS_CATMULL_ROM;
    } else {
        out.curveType = CLAY_CURVE_TYPE_CUBIC;
        if (curve.interpolation == InterpolationType::NativeBezier)
            out.basis = CLAY_CURVE_BASIS_BEZIER;
        else if (curve.interpolation == InterpolationType::NativeBspline)
            out.basis = CLAY_CURVE_BASIS_BSPLINE;
        else
            out.basis = CLAY_CURVE_BASIS_CATMULL_ROM;
    }
    if (curve.closed)
        out.wrap = CLAY_CURVE_WRAP_PERIODIC;
    else if (curve.pinned)
        out.wrap = CLAY_CURVE_WRAP_PINNED;
    else
        out.wrap = CLAY_CURVE_WRAP_NONPERIODIC;
}

std::string ComputeCurveRailValueHash(std::span<const Vec3> worldControlPoints,
                                      InterpolationType interpolation,
                                      bool closed) {
    StableHash64 hash;
    // Match clay::CurveRailInterpolation enum order: Linear=0, CatmullRom=1, Bezier=2
    uint8_t interpByte = 1u;
    if (interpolation == InterpolationType::Linear) interpByte = 0u;
    else if (interpolation == InterpolationType::NativeBezier) interpByte = 2u;
    const uint8_t closedByte = closed ? 1u : 0u;
    const uint64_t count = static_cast<uint64_t>(worldControlPoints.size());
    hash.Scalar(interpByte);
    hash.Scalar(closedByte);
    hash.Scalar(count);
    for (const Vec3 p : worldControlPoints) {
        hash.Float(p.x);
        hash.Float(p.y);
        hash.Float(p.z);
    }
    return hash.Hex();
}

CurveRailSampleOutput SampleCurveRail(const CurveStateData& curve,
                                      const CurveRailSamplingPolicy& policy) {
    CurveRailSampleOutput result;
    if (!curve.HasEditableControlPoints()) {
        AddDiag(result, "native_curve_basis_unsupported", "/curveId",
                "Rails require Linear, clamped Catmull-Rom, or valid Bezier interpolation.");
        return result;
    }
    if (curve.controlPoints.size() > kMaxCurveRailSamples) {
        AddDiag(result, "curve_point_limit_exceeded", "/curveId",
                "CurveObject exceeds the supported modeling-rail point limit.");
        return result;
    }
    if (curve.curveVertexCounts.size() > 1u) {
        AddDiag(result, "multi_spline_curve_unsupported", "/curveId",
                "Surface rails require a CurveObject containing exactly one spline.");
        return result;
    }
    if (curve.curveVertexCounts.size() == 1u &&
        curve.curveVertexCounts.front() != static_cast<int32_t>(curve.controlPoints.size())) {
        AddDiag(result, "invalid_curve_topology", "/curveId",
                "CurveObject spline counts do not cover its control points.");
        return result;
    }

    std::vector<Vec3> controlPoints;
    controlPoints.reserve(curve.controlPoints.size());
    for (Vec3 p : curve.controlPoints)
        controlPoints.push_back(curve.worldTransform.TransformPoint(p));

    result.referenceFrame = CurveRailReferenceFrame{
        curve.worldTransform.GetTranslation(),
        curve.worldTransform.TransformVector({1.0f, 0.0f, 0.0f}).Normalized(),
        curve.worldTransform.TransformVector({0.0f, 1.0f, 0.0f}).Normalized(),
        curve.worldTransform.TransformVector({0.0f, 0.0f, 1.0f}).Normalized(),
    };
    result.valueHash = ComputeCurveRailValueHash(controlPoints, curve.interpolation, curve.closed);
    result.sourceRevision = curve.ComputeStateRevision() + ":" + result.valueHash;

    const bool bezier = curve.interpolation == InterpolationType::NativeBezier;
    if (curve.interpolation != InterpolationType::Linear &&
        curve.interpolation != InterpolationType::CatmullRom && !bezier) {
        AddDiag(result, "invalid_interpolation", "/interpolation", "Unknown rail interpolation.");
        return result;
    }
    if (bezier && (curve.closed
            ? (controlPoints.size() < 3u || controlPoints.size() % 3u != 0u)
            : (controlPoints.size() < 4u || (controlPoints.size() - 1u) % 3u != 0u))) {
        AddDiag(result, "invalid_bezier_controls", "/controlPoints",
                "Cubic Bezier rails require 3*n+1 open or 3*n periodic controls.");
        return result;
    }
    for (size_t i = 0; i < controlPoints.size(); ++i) {
        if (!IsFinite(controlPoints[i])) {
            AddDiag(result, "non_finite_point", "/controlPoints/" + std::to_string(i),
                    "Curve rail points must be finite.");
            return result;
        }
    }

    const float tolerance = RailTolerance(controlPoints);
    bool seamOmitted = false;
    if (!bezier && curve.closed && controlPoints.size() >= 2u &&
        clay::ext::Distance(controlPoints.front(), controlPoints.back()) <= tolerance) {
        controlPoints.pop_back();
        seamOmitted = true;
    }
    const size_t minCount = curve.closed ? 3u : 2u;
    if (controlPoints.size() < minCount) {
        AddDiag(result, "underspecified_rail", "/controlPoints",
                curve.closed
                    ? "A closed rail requires at least three distinct points."
                    : "An open rail requires at least two distinct points.");
        return result;
    }
    for (size_t i = 1; i < controlPoints.size(); ++i) {
        if (!bezier && clay::ext::Distance(controlPoints[i - 1u], controlPoints[i]) <= tolerance) {
            AddDiag(result, "zero_length_segment", "/controlPoints/" + std::to_string(i),
                    "Consecutive rail points must be distinct.");
            return result;
        }
    }
    if (!bezier && curve.closed &&
        clay::ext::Distance(controlPoints.back(), controlPoints.front()) <= tolerance) {
        AddDiag(result, "zero_length_segment", "/controlPoints/0",
                "Closed rail seam endpoints must be distinct after duplicate-seam canonicalization.");
        return result;
    }

    if (policy.maxSamples < 2u || policy.maxSamples > kMaxCurveRailSamples) {
        AddDiag(result, "sample_limit_out_of_range", "/sampling/maxSamples",
                "maxSamples is outside the supported range.");
        return result;
    }
    if (policy.mode == CurveRailSamplingMode::ControlPoints &&
        curve.interpolation != InterpolationType::Linear) {
        AddDiag(result, "unsupported_sampling_policy", "/sampling/mode",
                "controlPoints sampling is legal only for Linear rails.");
        return result;
    }
    if (policy.mode == CurveRailSamplingMode::ControlPoints &&
        controlPoints.size() > policy.maxSamples) {
        AddDiag(result, "sample_count_out_of_range", "/sampling/maxSamples",
                "Control-point count exceeds the declared sample bound.");
        return result;
    }

    const ArcTable table = BuildArcTable(controlPoints, curve.interpolation, curve.closed);
    if (!std::isfinite(table.totalLength) || table.totalLength <= tolerance) {
        AddDiag(result, "zero_length_rail", "/controlPoints",
                "Curve rail has no measurable length.");
        return result;
    }

    result.closed = curve.closed;
    result.duplicateSeamPointOmitted = seamOmitted;
    result.totalLength = table.totalLength;

    const BasisCurveType basis = NumericBasis(curve.interpolation);
    if (policy.mode == CurveRailSamplingMode::ControlPoints) {
        result.points = controlPoints;
        result.tangents.reserve(controlPoints.size());
        result.parameters.reserve(controlPoints.size());
        result.distances.reserve(controlPoints.size());
        float distance = 0.0f;
        for (size_t i = 0; i < controlPoints.size(); ++i) {
            if (i > 0u)
                distance += clay::ext::Distance(controlPoints[i], controlPoints[i - 1u]);
            result.distances.push_back(distance);
            const float param = curve.closed
                ? distance / table.totalLength
                : (controlPoints.size() > 1u
                       ? static_cast<float>(i) / static_cast<float>(controlPoints.size() - 1u)
                       : 0.0f);
            result.parameters.push_back(param);
            result.tangents.push_back(EvaluateBasisCurve(
                controlPoints, BasisCurveType::Linear, curve.closed, false, {}, param, true));
        }
        if (!curve.closed && !result.distances.empty())
            result.totalLength = result.distances.back();
        result.success = true;
        return result;
    }

    size_t sampleCount = policy.count;
    if (policy.mode == CurveRailSamplingMode::MaxSegmentLength) {
        if (!std::isfinite(policy.maxSegmentLength) || policy.maxSegmentLength <= 0.0f) {
            AddDiag(result, "invalid_segment_length", "/sampling/maxSegmentLength",
                    "maxSegmentLength must be positive and finite.");
            return result;
        }
        const size_t segCount = static_cast<size_t>(std::ceil(table.totalLength / policy.maxSegmentLength));
        sampleCount = curve.closed
            ? std::max<size_t>(3u, segCount)
            : std::max<size_t>(2u, segCount + 1u);
    }
    const size_t minSamples = curve.closed ? 3u : 2u;
    if (sampleCount < minSamples || sampleCount > policy.maxSamples) {
        AddDiag(result, "sample_count_out_of_range", "/sampling/count",
                "Resolved sample count is outside the declared bounds.");
        return result;
    }

    result.points.reserve(sampleCount);
    result.tangents.reserve(sampleCount);
    result.parameters.reserve(sampleCount);
    result.distances.reserve(sampleCount);
    for (size_t i = 0; i < sampleCount; ++i) {
        const float fraction = curve.closed
            ? static_cast<float>(i) / static_cast<float>(sampleCount)
            : static_cast<float>(i) / static_cast<float>(sampleCount - 1u);
        const float dist = table.totalLength * fraction;
        const float param = ParameterAtDistance(table, dist);
        result.distances.push_back(dist);
        result.parameters.push_back(param);
        result.points.push_back(EvaluateBasisCurve(controlPoints, basis, curve.closed, false, {}, param, false));
        result.tangents.push_back(EvaluateBasisCurve(controlPoints, basis, curve.closed, false, {}, param, true));
    }
    result.success = true;
    return result;
}

bool IntersectRayPlane(const Ray& ray, Vec3 planeOrigin, Vec3 planeNormal, Vec3& outPoint) noexcept {
    float t = 0.0f;
    if (!ray.IntersectPlane(planeOrigin, planeNormal, t))
        return false;
    outPoint = ray.origin + ray.direction * t;
    return true;
}

float PointToSegmentDistanceSq(Vec2 p, Vec2 a, Vec2 b, float* outU) noexcept {
    const Vec2 ab = b - a;
    const float lenSq = ab.LengthSq();
    const float u = lenSq > 1e-8f ? std::clamp((p - a).Dot(ab) / lenSq, 0.0f, 1.0f) : 0.0f;
    if (outU) *outU = u;
    const Vec2 closest = a + ab * u;
    return (p - closest).LengthSq();
}

} // namespace clay::curves
