#include "CurveOperations.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <set>

namespace clay::curves {
namespace {

std::mutex gHotStateMutex;
CurvesHotState gHotState{};

constexpr size_t kMaxResamplePoints = 16384u;

bool Fail(std::string* error, std::string message) {
    if (error)
        *error = std::move(message);
    return false;
}

Vec3 EvaluateLocal(const CurveStateData& curve, float parameter) noexcept {
    const BasisCurveType basis = curve.interpolation == InterpolationType::Linear
        ? BasisCurveType::Linear
        : curve.interpolation == InterpolationType::NativeBezier
            ? BasisCurveType::Bezier
            : BasisCurveType::CatmullRom;
    return EvaluateBasisCurve(curve.controlPoints, basis, curve.closed, false, {}, parameter, false);
}

bool SamePoint(Vec3 a, Vec3 b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

struct WorldArcLengthTable {
    std::vector<Vec3> positions;
    std::vector<float> distances;
    float totalLength = 0.0f;
};

WorldArcLengthTable BuildWorldArcLengthTable(const CurveStateData& curve) {
    WorldArcLengthTable table;
    const size_t controlPointCount = static_cast<size_t>(curve.ControlPointCount());
    const size_t segmentCount = curve.interpolation == InterpolationType::NativeBezier
        ? (controlPointCount - (curve.closed ? 0u : 1u)) / 3u
        : controlPointCount - (curve.closed ? 0u : 1u);
    const size_t sampleCount = std::max<size_t>(1u, segmentCount * 32u);
    table.positions.reserve(sampleCount + 1u);
    table.distances.reserve(sampleCount + 1u);
    for (size_t index = 0; index <= sampleCount; ++index) {
        const float parameter = static_cast<float>(index) / static_cast<float>(sampleCount);
        const Vec3 position = curve.EvaluatePosition(parameter);
        if (!table.positions.empty())
            table.totalLength += (position - table.positions.back()).Length();
        table.positions.push_back(position);
        table.distances.push_back(table.totalLength);
    }
    return table;
}

Vec3 SampleWorldArcLength(const WorldArcLengthTable& table, float distance) noexcept {
    if (table.positions.empty())
        return {};
    if (distance <= 0.0f)
        return table.positions.front();
    if (distance >= table.totalLength)
        return table.positions.back();
    const auto following = std::lower_bound(table.distances.begin(), table.distances.end(), distance);
    const size_t followingIndex = static_cast<size_t>(std::distance(table.distances.begin(), following));
    const size_t previousIndex = followingIndex - 1u;
    const float span = table.distances[followingIndex] - table.distances[previousIndex];
    const float fraction =
        span > std::numeric_limits<float>::epsilon() ? (distance - table.distances[previousIndex]) / span : 0.0f;
    return clay::ext::Lerp(table.positions[previousIndex], table.positions[followingIndex], fraction);
}

void SmoothWorldPoints(std::vector<Vec3>& points, bool closed, int iterations) {
    if (iterations <= 0 || points.size() < (closed ? 3u : 2u))
        return;

    std::vector<Vec3> next(points.size());
    for (int iteration = 0; iteration < iterations; ++iteration) {
        next = points;
        const size_t begin = closed ? 0u : 1u;
        const size_t end = closed ? points.size() : points.size() - 1u;
        for (size_t index = begin; index < end; ++index) {
            const size_t previous = index == 0u ? points.size() - 1u : index - 1u;
            const size_t following = (index + 1u) % points.size();
            const Vec3 neighborAverage = (points[previous] + points[following]) * 0.5f;
            next[index] = points[index] * 0.5f + neighborAverage * 0.5f;
        }
        points.swap(next);
    }
}

uint32_t OtherVertex(const std::pair<uint32_t, uint32_t>& edge, uint32_t vertex) noexcept {
    return edge.first == vertex ? edge.second : edge.first;
}

} // namespace

bool ValidateCurveTopology(size_t count, InterpolationType type, bool closed) noexcept {
    if (count > 16384u) return false;
    if (type == InterpolationType::NativeBezier)
        return closed ? (count >= 3u && count % 3u == 0u) : (count >= 4u && count % 3u == 1u);
    return (type == InterpolationType::Linear || type == InterpolationType::CatmullRom) &&
           count >= (closed ? 3u : 2u);
}

bool BuildCurveConversionPlan(const CurveStateData& curve,
                              InterpolationType type,
                              std::vector<Vec3>& points,
                              std::string* error) {
    if (!curve.HasEditableControlPoints() || curve.curveVertexCounts.size() > 1u)
        return Fail(error, "Conversion requires one editable spline.");
    const auto& source = curve.controlPoints;
    const auto from = curve.interpolation;
    if (type == from) {
        points = source;
        return true;
    }
    if (type == InterpolationType::Linear) {
        if (from == InterpolationType::NativeBezier) {
            points.clear();
            points.reserve((source.size() + 2u) / 3u);
            for (size_t i = 0; i < source.size(); i += 3u)
                points.push_back(source[i]);
        } else {
            points = source;
        }
    } else if (type == InterpolationType::NativeBezier) {
        const int n = static_cast<int>(source.size());
        const int segments = curve.closed ? n : n - 1;
        if (segments * 3 + (curve.closed ? 0 : 1) > 16384)
            return Fail(error, "Conversion exceeds the 16384 CV limit.");
        const auto at = [&](int i) {
            return source[static_cast<size_t>(curve.closed ? (i + n) % n : std::clamp(i, 0, n - 1))];
        };
        points.clear();
        points.reserve(static_cast<size_t>(segments * 3 + 1));
        for (int s = 0; s < segments; ++s) {
            const Vec3 a = at(s);
            const Vec3 b = at(s + 1);
            points.push_back(a);
            const bool linear = from == InterpolationType::Linear;
            points.push_back(a + (linear ? (b - a) / 3.0f : (b - at(s - 1)) / 6.0f));
            points.push_back(b - (linear ? (b - a) / 3.0f : (at(s + 2) - a) / 6.0f));
        }
        if (!curve.closed)
            points.push_back(source.back());
    } else if (from == InterpolationType::NativeBezier) {
        const int segments = static_cast<int>((source.size() - (curve.closed ? 0u : 1u)) / 3u);
        const int samples = std::min(16383, segments * 8);
        points.clear();
        points.reserve(static_cast<size_t>(samples + 1));
        for (int i = 0; i < samples + (curve.closed ? 0 : 1); ++i)
            points.push_back(EvaluateLocal(curve, static_cast<float>(i) / static_cast<float>(samples)));
    } else {
        points = source;
    }
    return ValidateCurveTopology(points.size(), type, curve.closed) ||
           Fail(error, "Invalid converted curve topology.");
}

bool BuildCurveInsertionPlan(const CurveStateData& curve,
                             float parameter,
                             Vec3 worldPosition,
                             std::vector<Vec3>& points,
                             int& insertedIndex,
                             std::string* error) {
    if (!curve.HasEditableControlPoints() || curve.curveVertexCounts.size() > 1u)
        return Fail(error, "Insertion requires one editable spline.");
    if (!curve.HasInvertibleTransform())
        return Fail(error, "Curve editing requires an invertible object transform.");
    if (!std::isfinite(parameter) || parameter <= 0.0f || parameter >= 1.0f)
        return Fail(error, "Insertion parameter must be strictly between zero and one.");
    const bool bezier = curve.interpolation == InterpolationType::NativeBezier;
    const int n = curve.ControlPointCount();
    const int segments = bezier ? (n - (curve.closed ? 0 : 1)) / 3 : n - (curve.closed ? 0 : 1);
    const float scaled = parameter * static_cast<float>(segments);
    const int segment = std::min(static_cast<int>(scaled), segments - 1);
    const float u = scaled - static_cast<float>(segment);
    if (u < 1e-4f || u > 1.0f - 1e-4f)
        return Fail(error, "A control point already exists at this parameter.");
    if (n + (bezier ? 3 : 1) > 16384)
        return Fail(error, "Insertion exceeds the 16384 CV limit.");
    points = curve.controlPoints;
    const Vec3 local = curve.worldTransform.Inverse().TransformPoint(worldPosition);
    if (!bezier) {
        insertedIndex = segment + 1;
        points.insert(points.begin() + insertedIndex, local);
        if (curve.interpolation == InterpolationType::CatmullRom) {
            const int count = n + 1;
            const auto wrapped = [&](int i) {
                return curve.closed ? (i + count) % count : std::clamp(i, 0, count - 1);
            };
            std::vector<int> variables;
            for (int d = -2; d <= 2; ++d) {
                const int i = wrapped(insertedIndex + d);
                if (i == insertedIndex || (!curve.closed && (i == 0 || i == count - 1)) ||
                    std::find(variables.begin(), variables.end(), i) != variables.end()) {
                    continue;
                }
                variables.push_back(i);
            }
            double normal[4][4] = {};
            Vec3 rhs[4] = {};
            const int newSegments = segments + 1;
            const int first = std::max(0, segment - 3);
            const int spanCount = curve.closed
                ? std::min(newSegments, 8)
                : std::min(newSegments, segment + 5) - first;
            for (int span = 0; span < spanCount; ++span) {
                const int s = curve.closed
                    ? (segment - 3 + span + newSegments) % newSegments
                    : first + span;
                for (int sample = 0; sample <= 8; ++sample) {
                    const float v = static_cast<float>(sample) / 8.0f;
                    const float v2 = v * v;
                    const float v3 = v2 * v;
                    float old = static_cast<float>(s) + v;
                    if (s == segment) old = static_cast<float>(segment) + u * v;
                    else if (s == segment + 1) old = static_cast<float>(segment) + u + (1.0f - u) * v;
                    else if (s > segment + 1) old -= 1.0f;
                    const Vec3 target = EvaluateLocal(curve, old / static_cast<float>(segments));
                    const float weights[4] = {
                        (-v + 2.0f * v2 - v3) * 0.5f,
                        (2.0f - 5.0f * v2 + 3.0f * v3) * 0.5f,
                        (v + 4.0f * v2 - 3.0f * v3) * 0.5f,
                        (-v2 + v3) * 0.5f
                    };
                    float coefficients[4] = {};
                    Vec3 fixed;
                    for (int k = 0; k < 4; ++k) {
                        const int index = wrapped(s + k - 1);
                        const auto it = std::find(variables.begin(), variables.end(), index);
                        if (it == variables.end())
                            fixed += points[static_cast<size_t>(index)] * weights[k];
                        else
                            coefficients[it - variables.begin()] += weights[k];
                    }
                    for (size_t i = 0; i < variables.size(); ++i) {
                        rhs[i] += (target - fixed) * coefficients[i];
                        for (size_t j = 0; j < variables.size(); ++j)
                            normal[i][j] += static_cast<double>(coefficients[i]) * static_cast<double>(coefficients[j]);
                    }
                }
            }
            for (size_t i = 0; i < variables.size(); ++i) {
                normal[i][i] += 0.1;
                rhs[i] += points[static_cast<size_t>(variables[i])] * 0.1f;
            }
            for (size_t i = 0; i < variables.size(); ++i) {
                const double pivot = normal[i][i];
                for (size_t j = i; j < variables.size(); ++j) normal[i][j] /= pivot;
                rhs[i] = rhs[i] / static_cast<float>(pivot);
                for (size_t j = 0; j < variables.size(); ++j) {
                    if (i == j) continue;
                    const double factor = normal[j][i];
                    for (size_t k = i; k < variables.size(); ++k)
                        normal[j][k] -= factor * normal[i][k];
                    rhs[j] = rhs[j] - rhs[i] * static_cast<float>(factor);
                }
            }
            for (size_t i = 0; i < variables.size(); ++i)
                points[static_cast<size_t>(variables[i])] = rhs[i];
        }
        return true;
    }

    const int start = segment * 3;
    const Vec3 a = points[static_cast<size_t>(start)];
    const Vec3 b = points[static_cast<size_t>(start + 1)];
    const Vec3 c = points[static_cast<size_t>(start + 2)];
    const Vec3 d = points[static_cast<size_t>((start + 3) % n)];
    const Vec3 ab = clay::ext::Lerp(a, b, u);
    const Vec3 bc = clay::ext::Lerp(b, c, u);
    const Vec3 cd = clay::ext::Lerp(c, d, u);
    const Vec3 abc = clay::ext::Lerp(ab, bc, u);
    const Vec3 bcd = clay::ext::Lerp(bc, cd, u);
    const Vec3 split = clay::ext::Lerp(abc, bcd, u);
    const Vec3 delta = local - split;
    points[static_cast<size_t>(start + 1)] = ab;
    points[static_cast<size_t>(start + 2)] = abc + delta;
    insertedIndex = start + 3;
    points.insert(points.begin() + insertedIndex, {local, bcd + delta, cd});
    return true;
}

bool BuildCurveRemovalPlan(const CurveStateData& curve,
                           int index,
                           std::vector<Vec3>& points,
                           std::string* error) {
    if (!curve.HasEditableControlPoints() || curve.curveVertexCounts.size() > 1u)
        return Fail(error, "Removal requires one editable spline.");
    const bool bezier = curve.interpolation == InterpolationType::NativeBezier;
    const int n = curve.ControlPointCount();
    if (index < 0 || index >= n || (bezier && index % 3 != 0))
        return Fail(error, "Removal requires an anchor index, not a Bezier handle.");
    if (!ValidateCurveTopology(static_cast<size_t>(n - (bezier ? 3 : 1)), curve.interpolation, curve.closed))
        return Fail(error, "Removal would leave too few control points.");
    points = curve.controlPoints;
    if (!bezier) {
        points.erase(points.begin() + index);
    } else if (!curve.closed && index == 0) {
        points.erase(points.begin(), points.begin() + 3);
    } else if (!curve.closed && index == n - 1) {
        points.erase(points.end() - 3, points.end());
    } else {
        const int previous = (index + n - 3) % n;
        const int next = (index + 3) % n;
        const int outgoing = (previous + 1) % n;
        const int incoming = (next + n - 1) % n;
        const float inLength = (points[static_cast<size_t>(index)] -
                                points[static_cast<size_t>((index + n - 1) % n)]).Length();
        const float outLength = (points[static_cast<size_t>((index + 1) % n)] -
                                 points[static_cast<size_t>(index)]).Length();
        const float split = (inLength + outLength > 1e-8f)
            ? std::clamp(inLength / (inLength + outLength), 0.001f, 0.999f)
            : 0.5f;
        const int segments = (n - (curve.closed ? 0 : 1)) / 3;
        double aa = 0.0, ab = 0.0, bb = 0.0;
        Vec3 ar, br;
        for (int sample = 1; sample < 64; ++sample) {
            const float t = static_cast<float>(sample) / 64.0f;
            const float v = 1.0f - t;
            float old = static_cast<float>(previous) / 3.0f +
                        (t < split ? t / split : 1.0f + (t - split) / (1.0f - split));
            if (old > static_cast<float>(segments)) old -= static_cast<float>(segments);
            const Vec3 target = EvaluateLocal(curve, old / static_cast<float>(segments));
            const Vec3 residual = target -
                                  points[static_cast<size_t>(previous)] * (v * v * v) -
                                  points[static_cast<size_t>(next)] * (t * t * t);
            const float a = 3.0f * v * v * t;
            const float b = 3.0f * v * t * t;
            aa += static_cast<double>(a) * static_cast<double>(a);
            ab += static_cast<double>(a) * static_cast<double>(b);
            bb += static_cast<double>(b) * static_cast<double>(b);
            ar += residual * a;
            br += residual * b;
        }
        const double determinant = aa * bb - ab * ab;
        if (determinant > 1e-10) {
            points[static_cast<size_t>(outgoing)] =
                (ar * static_cast<float>(bb) - br * static_cast<float>(ab)) / static_cast<float>(determinant);
            points[static_cast<size_t>(incoming)] =
                (br * static_cast<float>(aa) - ar * static_cast<float>(ab)) / static_cast<float>(determinant);
        }
        if (index == 0) {
            std::rotate(points.begin(), points.begin() + 3, points.end());
            index = n - 3;
        }
        points.erase(points.begin() + index - 1, points.begin() + index + 2);
    }
    return true;
}

bool BuildCurveSmoothTangentsPlan(const CurveStateData& curve,
                                  const std::vector<int>& handleIndices,
                                  std::vector<Vec3>& points,
                                  std::string* error) {
    if (!curve.HasEditableControlPoints() ||
        curve.interpolation != InterpolationType::NativeBezier ||
        curve.curveVertexCounts.size() > 1u) {
        return Fail(error, "Smoothing tangents requires one editable Bezier spline.");
    }
    if (handleIndices.empty())
        return Fail(error, "Select at least one Bezier handle.");
    const auto& source = curve.controlPoints;
    const int count = curve.ControlPointCount();
    std::set<int> handles, anchors;
    for (int index : handleIndices) {
        if (index < 0 || index >= count || index % 3 == 0 || !handles.insert(index).second) {
            return Fail(error,
                        "Handle indices must be unique, in range, and identify Bezier handles rather than anchors.");
        }
        anchors.insert(index % 3 == 1 ? index - 1 : (index + 1) % count);
    }
    points = source;
    for (int anchor : anchors) {
        const int incoming = anchor > 0 ? anchor - 1 : (curve.closed ? count - 1 : -1);
        const int outgoing = anchor + 1 < count ? anchor + 1 : -1;
        const int previous = anchor > 0 ? anchor - 3 : (curve.closed ? count - 3 : -1);
        const int next = anchor + 3 < count ? anchor + 3 : (curve.closed ? 0 : -1);
        const Vec3 p = source[static_cast<size_t>(anchor)];
        Vec3 direction = (previous >= 0 && next >= 0)
            ? source[static_cast<size_t>(next)] - source[static_cast<size_t>(previous)]
            : (next >= 0 ? source[static_cast<size_t>(next)] - p : p - source[static_cast<size_t>(previous)]);
        constexpr float epsilon = 1e-7f;
        if (direction.Length() <= epsilon && next >= 0) direction = source[static_cast<size_t>(next)] - p;
        if (direction.Length() <= epsilon && previous >= 0) direction = p - source[static_cast<size_t>(previous)];
        if (direction.Length() <= epsilon && incoming >= 0 && outgoing >= 0)
            direction = source[static_cast<size_t>(outgoing)] - source[static_cast<size_t>(incoming)];
        if (direction.Length() <= epsilon && outgoing >= 0) direction = source[static_cast<size_t>(outgoing)] - p;
        if (direction.Length() <= epsilon && incoming >= 0) direction = p - source[static_cast<size_t>(incoming)];
        const float length = direction.Length();
        if (!std::isfinite(length) || length <= epsilon)
            return Fail(error, "Coincident CVs and collapsed handles do not define a tangent direction.");
        direction = direction / length;
        const auto smooth = [&](int handle, int neighbor, float sign) {
            if (handle < 0) return;
            float handleLength = (source[static_cast<size_t>(handle)] - p).Length();
            if (handleLength <= epsilon && neighbor >= 0)
                handleLength = (source[static_cast<size_t>(neighbor)] - p).Length() / 3.0f;
            points[static_cast<size_t>(handle)] = p + direction * (sign * handleLength);
        };
        smooth(incoming, previous, -1.0f);
        smooth(outgoing, next, 1.0f);
    }
    return true;
}

bool BuildCurveClosurePlan(const CurveStateData& curve,
                           bool targetStart,
                           std::vector<Vec3>& points,
                           std::string* error) {
    if (!curve.HasEditableControlPoints() || curve.closed || curve.curveVertexCounts.size() > 1u)
        return Fail(error, "Closing requires one editable open spline.");
    const auto& source = curve.controlPoints;
    if (source.empty() || !ValidateCurveTopology(source.size() - 1u, curve.interpolation, true))
        return Fail(error, "Merging the endpoints would leave too few anchors for a closed curve.");
    points.assign(source.begin(), source.end() - 1);
    const Vec3 delta = targetStart ? (source.front() - source.back()) : (source.back() - source.front());
    if (!targetStart) points.front() = source.back();
    if (curve.interpolation == InterpolationType::NativeBezier) {
        points[targetStart ? points.size() - 1u : 1u] += delta;
    }
    return true;
}

bool BuildCurveResamplePlan(const CurveStateData& curve,
                            const CurveResampleOptions& options,
                            InterpolationType interpolation,
                            CurveResamplePlan& output,
                            std::string* error) {
    output = {};
    if (error) error->clear();

    if (!curve.HasEditableControlPoints())
        return Fail(error, "Resample requires an editable Linear, CatmullRom or Bezier curve.");
    if (!curve.HasInvertibleTransform())
        return Fail(error, "World-space resampling requires an invertible object transform.");
    if (curve.curveVertexCounts.size() > 1u)
        return Fail(error, "Resampling multi-strand curve objects is not supported.");
    if (options.smoothIterations < 0 || options.smoothIterations > 100)
        return Fail(error, "Smooth iterations must be between 0 and 100.");

    const bool sourceBezier = curve.interpolation == InterpolationType::NativeBezier;
    const bool outputBezier = interpolation == InterpolationType::NativeBezier;
    const size_t sourceCount = static_cast<size_t>(curve.ControlPointCount());
    size_t pointCount = sourceBezier ? (sourceCount + 2u) / 3u : sourceCount;
    if (options.mode == CurveResampleMode::None && options.smoothIterations == 0 &&
        interpolation == curve.interpolation) {
        output.localPoints = curve.controlPoints;
        return true;
    }
    const WorldArcLengthTable arcLength = BuildWorldArcLengthTable(curve);
    const float totalLength = arcLength.totalLength;
    if (options.mode == CurveResampleMode::Count) {
        pointCount = options.count;
    } else if (options.mode == CurveResampleMode::Density) {
        if (!std::isfinite(options.density) || options.density <= 0.0f)
            return Fail(error, "Density must be positive and finite.");
        const double requestedSegments = std::ceil(static_cast<double>(totalLength) * options.density);
        if (requestedSegments > static_cast<double>(kMaxResamplePoints))
            return Fail(error, "Density resolves to more than 16384 points.");
        const size_t segments = std::max<size_t>(1u, static_cast<size_t>(requestedSegments));
        pointCount = curve.closed ? std::max<size_t>(3u, segments) : segments + 1u;
    }

    const size_t minimum = curve.closed ? 3u : 2u;
    const size_t maximum = outputBezier
        ? (kMaxResamplePoints + (curve.closed ? 0u : 2u)) / 3u
        : kMaxResamplePoints;
    if (pointCount < minimum || pointCount > maximum) {
        return Fail(error, "Resolved anchor count must be between " + std::to_string(minimum) +
                           " and " + std::to_string(maximum) + ".");
    }

    std::vector<Vec3> worldPoints;
    worldPoints.reserve(pointCount);
    if (options.mode == CurveResampleMode::None) {
        const Mat4 world = curve.worldTransform;
        const auto& controls = curve.controlPoints;
        for (size_t i = 0; i < controls.size(); i += sourceBezier ? 3u : 1u)
            worldPoints.push_back(world.TransformPoint(controls[i]));
    } else if (totalLength <= std::numeric_limits<float>::epsilon()) {
        return Fail(error, "Curve length must be greater than zero to resample.");
    } else {
        const size_t denominator = curve.closed ? pointCount : pointCount - 1u;
        for (size_t index = 0; index < pointCount; ++index) {
            const float distance = totalLength * (static_cast<float>(index) / static_cast<float>(denominator));
            worldPoints.push_back(SampleWorldArcLength(arcLength, distance));
        }
    }

    SmoothWorldPoints(worldPoints, curve.closed, options.smoothIterations);

    const Mat4 worldInverse = curve.worldTransform.Inverse();
    if (outputBezier) {
        const size_t segments = pointCount - (curve.closed ? 0u : 1u);
        output.localPoints.reserve(segments * 3u + (curve.closed ? 0u : 1u));
        const auto append = [&](Vec3 point) {
            output.localPoints.push_back(worldInverse.TransformPoint(point));
        };
        if (options.mode == CurveResampleMode::None && sourceBezier) {
            const Mat4 world = curve.worldTransform;
            const auto& controls = curve.controlPoints;
            for (size_t i = 0; i < controls.size(); ++i) {
                const size_t anchor = (i / 3u + (i % 3u == 2u ? 1u : 0u)) % pointCount;
                append(world.TransformPoint(controls[i]) +
                       worldPoints[anchor] - world.TransformPoint(controls[anchor * 3u]));
            }
        } else {
            for (size_t s = 0; s < segments; ++s) {
                const auto at = [&](int i) {
                    return worldPoints[curve.closed
                        ? static_cast<size_t>((i + static_cast<int>(pointCount)) % static_cast<int>(pointCount))
                        : static_cast<size_t>(std::clamp(i, 0, static_cast<int>(pointCount) - 1))];
                };
                const Vec3 a = at(static_cast<int>(s));
                const Vec3 d = at(static_cast<int>(s + 1));
                Vec3 b = a + (d - at(static_cast<int>(s) - 1)) / 6.0f;
                Vec3 c = d - (at(static_cast<int>(s + 2)) - a) / 6.0f;
                if (options.mode == CurveResampleMode::None &&
                    curve.interpolation == InterpolationType::Linear &&
                    options.smoothIterations == 0) {
                    b = a + (d - a) / 3.0f;
                    c = d - (d - a) / 3.0f;
                } else if (options.mode != CurveResampleMode::None && options.smoothIterations == 0) {
                    double aa = 0.0, ab = 0.0, bb = 0.0;
                    Vec3 ar, br;
                    for (int sample = 1; sample < 32; ++sample) {
                        const float t = static_cast<float>(sample) / 32.0f;
                        const float v = 1.0f - t;
                        const Vec3 target = SampleWorldArcLength(
                            arcLength, totalLength * ((static_cast<float>(s) + t) / static_cast<float>(segments)));
                        const Vec3 residual = target - a * (v * v * v) - d * (t * t * t);
                        const float wa = 3.0f * v * v * t;
                        const float wb = 3.0f * v * t * t;
                        aa += static_cast<double>(wa) * static_cast<double>(wa);
                        ab += static_cast<double>(wa) * static_cast<double>(wb);
                        bb += static_cast<double>(wb) * static_cast<double>(wb);
                        ar += residual * wa;
                        br += residual * wb;
                    }
                    const double det = aa * bb - ab * ab;
                    if (det > 1e-10) {
                        b = (ar * static_cast<float>(bb) - br * static_cast<float>(ab)) / static_cast<float>(det);
                        c = (br * static_cast<float>(aa) - ar * static_cast<float>(ab)) / static_cast<float>(det);
                    }
                }
                append(a);
                append(b);
                append(c);
            }
        }
        if ((options.mode != CurveResampleMode::None || !sourceBezier) && !curve.closed)
            append(worldPoints.back());
        return ValidateCurveTopology(output.localPoints.size(), interpolation, curve.closed) ||
               Fail(error, "Invalid resampled Bezier topology.");
    }

    output.localPoints.reserve(worldPoints.size());
    for (Vec3 world : worldPoints)
        output.localPoints.push_back(worldInverse.TransformPoint(world));

    if (output.localPoints.size() == curve.controlPoints.size()) {
        bool identical = true;
        for (size_t index = 0; index < output.localPoints.size(); ++index) {
            if (!SamePoint(output.localPoints[index], curve.controlPoints[index])) {
                identical = false;
                break;
            }
        }
        if (identical)
            output.localPoints = curve.controlPoints;
    }
    return true;
}

bool BuildMeshEdgeCurvePaths(const std::vector<MeshEdgeEndpoint>& edgeEndpoints,
                             std::vector<MeshEdgeCurvePath>& output,
                             std::string* error) {
    output.clear();
    if (error) error->clear();
    if (edgeEndpoints.empty())
        return Fail(error, "At least one mesh edge is required.");

    std::map<uint32_t, std::pair<uint32_t, uint32_t>> edges;
    std::map<uint32_t, std::vector<uint32_t>> adjacency;
    for (const MeshEdgeEndpoint& ep : edgeEndpoints) {
        if (edges.contains(ep.edgeId))
            return Fail(error, "Selected edge IDs must not contain duplicates.");
        if (ep.a == ep.b)
            return Fail(error, "Selected edge has invalid endpoints.");
        edges.emplace(ep.edgeId, std::make_pair(ep.a, ep.b));
        adjacency[ep.a].push_back(ep.edgeId);
        adjacency[ep.b].push_back(ep.edgeId);
    }
    for (auto& [vertex, incident] : adjacency) {
        (void)vertex;
        std::sort(incident.begin(), incident.end());
    }

    std::set<uint32_t> visited;
    const auto trace = [&](uint32_t start, uint32_t first, bool cycle, std::set<uint32_t>& traced) {
        MeshEdgeCurvePath path;
        path.closed = cycle;
        path.vertices.push_back(start);
        uint32_t current = start;
        uint32_t edge = first;
        bool hasEdge = true;
        while (hasEdge && !traced.contains(edge)) {
            traced.insert(edge);
            const uint32_t next = OtherVertex(edges.at(edge), current);
            path.vertices.push_back(next);
            if (cycle && next == start)
                break;
            const auto adjacent = adjacency.find(next);
            if (adjacent == adjacency.end() || adjacent->second.size() != 2u)
                break;
            const uint32_t candidate = adjacent->second[0] == edge ? adjacent->second[1] : adjacent->second[0];
            if (traced.contains(candidate))
                break;
            current = next;
            edge = candidate;
            hasEdge = true;
        }
        if (path.vertices.size() > 2u && path.vertices.front() == path.vertices.back()) {
            path.closed = true;
            path.vertices.pop_back();
        }
        return path;
    };

    for (const auto& [vertex, incident] : adjacency) {
        if (incident.size() == 2u)
            continue;
        for (uint32_t edge : incident) {
            if (visited.contains(edge))
                continue;
            MeshEdgeCurvePath path = trace(vertex, edge, false, visited);
            if (path.vertices.size() >= 2u)
                output.push_back(std::move(path));
        }
    }

    for (const auto& [edge, verts] : edges) {
        if (visited.contains(edge))
            continue;
        const uint32_t start = std::min(verts.first, verts.second);
        MeshEdgeCurvePath path = trace(start, edge, true, visited);
        if (path.vertices.size() >= 3u)
            output.push_back(std::move(path));
    }

    if (visited.size() != edges.size() || output.empty())
        return Fail(error, "Selected edges could not be decomposed into curves.");
    return true;
}

CurvesHotState GetCurvesHotState() noexcept {
    std::lock_guard<std::mutex> lock(gHotStateMutex);
    return gHotState;
}

void SetCurvesHotState(const CurvesHotState& state) noexcept {
    std::lock_guard<std::mutex> lock(gHotStateMutex);
    gHotState = state;
}

bool ReadCurveFromScene(const clay::ext::HostContext& host,
                        ClayCommandContext* ctx,
                        const std::string& primPath,
                        CurveStateData& outCurve,
                        bool* outPrimExists,
                        bool* outIsCurve) {
    outCurve = {};
    if (outPrimExists) *outPrimExists = false;
    if (outIsCurve) *outIsCurve = false;
    if (primPath.empty())
        return false;

    const clay::ext::Scene scene(host);
    const clay::ext::Curves curvesApi(host);
    if (!scene || !curvesApi)
        return false;

    auto handle = scene.FindPrim(ctx, primPath.c_str());
    if (!handle)
        return false;
    if (outPrimExists) *outPrimExists = true;

    auto typeId = scene.GetPrimTypeId(ctx, *handle);
    if (!typeId || *typeId != "curve")
        return false;
    if (outIsCurve) *outIsCurve = true;

    auto raw = curvesApi.ReadBasisCurves(ctx, primPath.c_str());
    if (!raw)
        return false;

    outCurve.id = primPath;
    HydrateCurveFromBasisCurves(*raw, outCurve);

    if (auto worldMat = scene.GetWorldMatrix(ctx, primPath.c_str()))
        outCurve.worldTransform = *worldMat;

    if (auto colorVal = scene.ReadPrimvar(ctx, primPath.c_str(), "displayColor")) {
        if (const auto* arr = colorVal->TryAs<std::vector<Vec3>>(); arr && !arr->empty()) {
            outCurve.hasDisplayColor = true;
            outCurve.displayColor = arr->front();
        } else if (const auto* single = colorVal->TryAs<Vec3>()) {
            outCurve.hasDisplayColor = true;
            outCurve.displayColor = *single;
        }
    }
    return true;
}

bool WriteCurveToScene(const clay::ext::HostContext& host,
                       ClayCommandContext* ctx,
                       const std::string& primPath,
                       const CurveStateData& curve,
                       std::string* outError) {
    const clay::ext::Curves curvesApi(host);
    if (!curvesApi) {
        if (outError) *outError = "Host does not provide clay.curves.";
        return false;
    }
    clay::ext::BasisCurvesData raw;
    FlushCurveToBasisCurves(curve, raw);
    auto res = curvesApi.WriteBasisCurves(ctx, primPath.c_str(), raw);
    if (!res) {
        if (outError) *outError = res.Error().message;
        return false;
    }
    return true;
}

bool PreviewCurveInScene(const clay::ext::HostContext& host,
                         ClayCommandContext* ctx,
                         const std::string& primPath,
                         const CurveStateData& curve,
                         std::string* outError) {
    const clay::ext::Curves curvesApi(host);
    if (!curvesApi) {
        if (outError) *outError = "Host does not provide clay.curves.";
        return false;
    }
    clay::ext::BasisCurvesData preview;
    preview.points = curve.controlPoints;
    if (!curve.curveVertexCounts.empty()) {
        preview.curveVertexCounts = curve.curveVertexCounts;
    } else if (!curve.controlPoints.empty()) {
        preview.curveVertexCounts.push_back(static_cast<int32_t>(curve.controlPoints.size()));
    }

    if (curve.interpolation == InterpolationType::Linear) {
        preview.curveType = CLAY_CURVE_TYPE_LINEAR;
        preview.basis = CLAY_CURVE_BASIS_CATMULL_ROM;
    } else {
        preview.curveType = CLAY_CURVE_TYPE_CUBIC;
        if (curve.interpolation == InterpolationType::NativeBezier)
            preview.basis = CLAY_CURVE_BASIS_BEZIER;
        else if (curve.interpolation == InterpolationType::NativeBspline)
            preview.basis = CLAY_CURVE_BASIS_BSPLINE;
        else
            preview.basis = CLAY_CURVE_BASIS_CATMULL_ROM;
    }
    if (curve.closed)
        preview.wrap = CLAY_CURVE_WRAP_PERIODIC;
    else if (curve.pinned)
        preview.wrap = CLAY_CURVE_WRAP_PINNED;
    else
        preview.wrap = CLAY_CURVE_WRAP_NONPERIODIC;

    auto res = curvesApi.PreviewBasisCurves(ctx, primPath.c_str(), preview);
    if (!res) {
        if (outError) *outError = res.Error().message;
        return false;
    }
    return true;
}

bool ClearCurvePreviewInScene(const clay::ext::HostContext& host,
                              ClayCommandContext* ctx,
                              const std::string& primPath) {
    const clay::ext::Curves curvesApi(host);
    if (!curvesApi) return false;
    return curvesApi.ClearBasisCurvesPreview(ctx, primPath.c_str()).Ok();
}

bool PreflightCurveEditSite(const clay::ext::HostContext& host,
                            ClayCommandContext* ctx,
                            const std::string& primPath,
                            bool topologyChanged,
                            const std::string& errorPath,
                            CurveError& outError) {
    outError = {};
    const clay::ext::Scene scene(host);
    const clay::ext::Curves curvesApi(host);
    std::string reason;
    if (!scene || !scene.IsEditTargetWritable(ctx, &reason)) {
        outError = {"unsupported_operation", errorPath, "The USD curve edit target is read-only."};
        return false;
    }
    if (!topologyChanged)
        return true;

    if (curvesApi) {
        if (auto raw = curvesApi.ReadBasisCurves(ctx, primPath.c_str())) {
            const size_t splineCount = std::max<size_t>(1u, raw->curveVertexCounts.size());
            if (raw->widths.size() > splineCount || raw->normals.size() > splineCount) {
                outError = {"unsupported_operation", errorPath,
                            "Topology edits require static points/counts and constant or uniform widths/normals."};
                return false;
            }
        }
    }

    if (auto primvars = scene.ListPrimvars(ctx, primPath.c_str())) {
        for (const auto& pv : *primvars) {
            if (pv.domain == CLAY_PRIMVAR_DOMAIN_VERTEX || pv.domain == CLAY_PRIMVAR_DOMAIN_VARYING) {
                outError = {"unsupported_operation", errorPath,
                            "Topology edits cannot remap vertex/varying primvars: " + pv.name};
                return false;
            }
        }
    }
    return true;
}

} // namespace clay::curves
