#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace clay::curves {

using clay::ext::Color4;
using clay::ext::Mat4;
using clay::ext::Quat;
using clay::ext::Ray;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::DegToRad;
using clay::ext::RadToDeg;
using clay::ext::kPi;
using clay::ext::kTwoPi;
using clay::ext::kHalfPi;

inline constexpr size_t kMaxCurveRailSamples = 16384u;

inline bool IsFinite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline float Upper3x3Determinant(const Mat4& m) noexcept {
    return m.Col0().Dot(m.Col1().Cross(m.Col2()));
}

struct StageSpace {
    ClayUpAxis upAxis = CLAY_UP_AXIS_Y;
    double metersPerUnit = 0.01;

    double UnitsPerMeter() const noexcept {
        if (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0)
            return 100.0;
        return 1.0 / metersPerUnit;
    }
    float UnitsFromMeters(double meters) const noexcept {
        return static_cast<float>(meters * UnitsPerMeter());
    }
};

enum class InterpolationType : uint8_t {
    Linear = 0,
    CatmullRom = 1,
    NativeBezier = 2,
    NativeBspline = 3,
};

enum class BasisCurveType : uint8_t {
    Linear = 0,
    CatmullRom = 1,
    Bezier = 2,
    Bspline = 3,
};

int BasisCurveSegmentCount(BasisCurveType basis, size_t count, bool closed, bool pinned) noexcept;
Vec3 EvaluateBasisCurve(std::span<const Vec3> points,
                        BasisCurveType basis,
                        bool closed,
                        bool pinned,
                        std::span<const Vec3> guides,
                        float t,
                        bool tangent) noexcept;

struct CurveStateData {
    std::string id;
    std::vector<Vec3> controlPoints;
    std::vector<int32_t> curveVertexCounts;
    InterpolationType interpolation = InterpolationType::CatmullRom;
    bool closed = false;
    bool pinned = false;
    std::vector<std::array<Vec3, 2>> endpointGuides;
    Mat4 worldTransform = Mat4::Identity();
    bool hasDisplayColor = false;
    Vec3 displayColor{0.5f, 0.5f, 0.5f};

    int ControlPointCount() const noexcept { return static_cast<int>(controlPoints.size()); }
    bool HasManagedInterpolation() const noexcept;
    bool HasEditableControlPoints() const noexcept;
    bool HasInvertibleTransform() const noexcept;
    int SegmentCount(size_t count) const noexcept;

    Vec3 EvalSpline(std::span<const Vec3> points, size_t splineIndex, float t, bool tangent) const noexcept;
    Vec3 EvalLocal(float t) const noexcept;
    Vec3 EvalLocalTangent(float t) const noexcept;
    Vec3 EvaluatePosition(float t) const noexcept;
    Vec3 EvaluateTangent(float t) const noexcept;

    float TotalLength(int samplesPerSegment = 16) const noexcept;
    float ParameterToDistance(float t, int samplesPerSegment = 16) const noexcept;
    float DistanceToParameter(float distance, int samplesPerSegment = 16) const noexcept;

    void BuildLocalPolyline(std::vector<Vec3>& outPoints,
                            std::vector<int32_t>* outCounts = nullptr) const;
    float NearestPolylineParameter(Vec3 worldPosition) const;
    std::string ComputeStateRevision() const;
};

void HydrateCurveFromBasisCurves(const clay::ext::BasisCurvesData& raw, CurveStateData& out);
void FlushCurveToBasisCurves(const CurveStateData& curve, clay::ext::BasisCurvesData& out);

enum class CurveRailSamplingMode : uint8_t {
    UniformArcLength = 0,
    MaxSegmentLength = 1,
    ControlPoints = 2,
};

struct CurveRailSamplingPolicy {
    CurveRailSamplingMode mode = CurveRailSamplingMode::UniformArcLength;
    size_t count = 16u;
    float maxSegmentLength = 1.0f;
    size_t maxSamples = kMaxCurveRailSamples;
};

struct CurveRailReferenceFrame {
    Vec3 origin;
    Vec3 right{1.0f, 0.0f, 0.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};
    Vec3 forward{0.0f, 0.0f, 1.0f};
};

struct CurveRailDiagnostic {
    std::string code;
    std::string path;
    std::string message;
};

struct CurveRailSampleOutput {
    bool success = false;
    bool closed = false;
    bool duplicateSeamPointOmitted = false;
    float totalLength = 0.0f;
    std::vector<Vec3> points;
    std::vector<Vec3> tangents;
    std::vector<float> parameters;
    std::vector<float> distances;
    CurveRailReferenceFrame referenceFrame;
    std::string valueHash;
    std::string sourceRevision;
    std::vector<CurveRailDiagnostic> diagnostics;
};

std::string ComputeCurveRailValueHash(std::span<const Vec3> worldControlPoints,
                                      InterpolationType interpolation,
                                      bool closed);

CurveRailSampleOutput SampleCurveRail(const CurveStateData& curve,
                                      const CurveRailSamplingPolicy& policy);

bool IntersectRayPlane(const Ray& ray, Vec3 planeOrigin, Vec3 planeNormal, Vec3& outPoint) noexcept;
float PointToSegmentDistanceSq(Vec2 p, Vec2 a, Vec2 b, float* outU = nullptr) noexcept;

} // namespace clay::curves
