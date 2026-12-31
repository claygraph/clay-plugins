#pragma once

#include <clay_ext/clay_ext.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace clay::surface_modeling {

using clay::ext::Mat4;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::kPi;

inline constexpr size_t kMaxInlineCurveRailPoints = 4096u;
inline constexpr size_t kMaxCurveRailSamples = 16384u;
inline constexpr const char* kCurveRailPayloadType = "clay.curveRail.v1";

inline constexpr size_t kMaxInlineIndexedMeshPoints = 4096u;
inline constexpr size_t kMaxInlineIndexedMeshFaces = 4096u;
inline constexpr size_t kMaxInlineIndexedMeshCorners = 16384u;
inline constexpr size_t kMaxIndexedMeshPoints = 1048576u;
inline constexpr size_t kMaxIndexedMeshFaces = 1048576u;
inline constexpr size_t kMaxIndexedMeshCorners = 4194304u;

inline bool IsFinite(Vec2 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

inline bool IsFinite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

enum class CurveRailSourceKind : uint8_t {
    CurveObject,
    Inline,
    Payload,
};

enum class CurveRailInterpolation : uint8_t {
    Linear,
    CatmullRom,
    Bezier,
};

enum class CurveRailCoordinateSpace : uint8_t {
    World,
};

enum class CurveRailSamplingMode : uint8_t {
    ControlPoints,
    UniformCount,
    MaxSegmentLength,
};

struct CurveRailReferenceFrame {
    Vec3 origin = {0.0f, 0.0f, 0.0f};
    Vec3 xAxis = {1.0f, 0.0f, 0.0f};
    Vec3 yAxis = {0.0f, 1.0f, 0.0f};
    Vec3 zAxis = {0.0f, 0.0f, 1.0f};
};

struct CurveObjectRailSource {
    std::string curveId;
    std::optional<std::string> expectedRevision;
};

struct CurveRailValue {
    std::vector<Vec3> points;
    CurveRailInterpolation interpolation = CurveRailInterpolation::Linear;
    bool closed = false;
    CurveRailCoordinateSpace space = CurveRailCoordinateSpace::World;
    std::optional<CurveRailReferenceFrame> referenceFrame;
};

struct InlineCurveRailSource {
    CurveRailValue value;
};

struct PayloadCurveRailSource {
    std::string payloadRef;
    std::string payloadType = kCurveRailPayloadType;
    std::optional<std::string> expectedHash;
};

struct CurveRailSource {
    using Value = std::variant<CurveObjectRailSource,
                               InlineCurveRailSource,
                               PayloadCurveRailSource>;

    Value value = InlineCurveRailSource{};

    CurveRailSourceKind Kind() const noexcept {
        if (std::holds_alternative<CurveObjectRailSource>(value))
            return CurveRailSourceKind::CurveObject;
        if (std::holds_alternative<PayloadCurveRailSource>(value))
            return CurveRailSourceKind::Payload;
        return CurveRailSourceKind::Inline;
    }
};

struct CurveRailSamplingPolicy {
    CurveRailSamplingMode mode = CurveRailSamplingMode::ControlPoints;
    size_t count = 0u;
    float maxSegmentLength = 0.0f;
    size_t maxSamples = kMaxCurveRailSamples;
};

struct CurveRailSnapshot {
    std::vector<Vec3> controlPoints;
    CurveRailInterpolation interpolation = CurveRailInterpolation::Linear;
    bool closed = false;
    CurveRailSourceKind sourceKind = CurveRailSourceKind::Inline;
    std::string sourceId;
    std::string sourceRevision;
    std::string valueHash;
    std::optional<CurveRailReferenceFrame> referenceFrame;
};

enum class DiagnosticSeverity : uint8_t {
    Warning,
    Error,
};

struct SurfaceDiagnostic {
    DiagnosticSeverity severity = DiagnosticSeverity::Error;
    std::string code;
    std::string path;
    std::string message;
};

enum class SurfaceWinding : uint8_t {
    CounterClockwise,
    Clockwise,
};

struct SurfaceOutputOptions {
    std::string name;
    std::optional<std::string> id;
    SurfaceWinding winding = SurfaceWinding::CounterClockwise;
    bool generateUVs = true;
};

enum class RevolveAxisMode : uint8_t {
    OpenEnds,
    Directional,
    Explicit,
};

enum class RevolveAxisSpace : uint8_t {
    Local,
    Global,
};

enum class RevolveCardinalAxis : uint8_t {
    X,
    Y,
    Z,
};

enum class RevolveAxisAnchorMode : uint8_t {
    NearestEndpoint,
    CurveOrigin,
    BoundsCenter,
    StartPoint,
    EndPoint,
    Point,
};

enum class RevolveResolvedAnchor : uint8_t {
    OpenEnds,
    NearestEndpoint,
    CurveOrigin,
    BoundsCenter,
    StartPoint,
    EndPoint,
    Point,
    Explicit,
};

struct RevolveAxisAnchor {
    RevolveAxisAnchorMode mode = RevolveAxisAnchorMode::NearestEndpoint;
    Vec3 point = {0.0f, 0.0f, 0.0f};
};

struct RevolveOpenEndsAxis {};

struct RevolveDirectionalAxis {
    using Direction = std::variant<RevolveCardinalAxis, Vec3>;

    RevolveAxisSpace space = RevolveAxisSpace::Local;
    Direction direction = RevolveCardinalAxis::Y;
    RevolveAxisAnchor anchor;
};

struct RevolveExplicitAxis {
    Vec3 origin = {0.0f, 0.0f, 0.0f};
    Vec3 direction = {0.0f, 1.0f, 0.0f};
};

struct RevolveAxisSpecification {
    using Value = std::variant<RevolveOpenEndsAxis,
                               RevolveDirectionalAxis,
                               RevolveExplicitAxis>;

    Value value = RevolveOpenEndsAxis{};
    bool flip = false;

    RevolveAxisMode Kind() const noexcept {
        if (std::holds_alternative<RevolveOpenEndsAxis>(value))
            return RevolveAxisMode::OpenEnds;
        if (std::holds_alternative<RevolveDirectionalAxis>(value))
            return RevolveAxisMode::Directional;
        return RevolveAxisMode::Explicit;
    }
};

struct ResolvedRevolveAxis {
    RevolveAxisMode requestedMode = RevolveAxisMode::OpenEnds;
    Vec3 origin = {0.0f, 0.0f, 0.0f};
    Vec3 direction = {0.0f, 1.0f, 0.0f};
    RevolveResolvedAnchor anchor = RevolveResolvedAnchor::OpenEnds;
    std::optional<size_t> anchorPointIndex;
};

struct RevolveRequest {
    CurveRailSource profile;
    RevolveAxisSpecification axis;
    float startAngleDegrees = 0.0f;
    float sweepAngleDegrees = 360.0f;
    size_t radialSegments = 32u;
    CurveRailSamplingPolicy profileSampling;
    bool capProfileStart = false;
    bool capProfileEnd = false;
    bool weldFullSweep = true;
    SurfaceOutputOptions output;
};

enum class LoftCorrespondenceMode : uint8_t {
    Explicit,
    Automatic,
};

struct LoftSectionRequest {
    CurveRailSource rail;
    bool reverse = false;
    size_t seamOffset = 0u;
};

struct LoftRequest {
    std::vector<LoftSectionRequest> sections;
    CurveRailSamplingPolicy sectionSampling;
    LoftCorrespondenceMode correspondence = LoftCorrespondenceMode::Explicit;
    CurveRailInterpolation longitudinalInterpolation = CurveRailInterpolation::Linear;
    size_t spansPerPair = 1u;
    bool closeAcrossSections = false;
    bool capStart = false;
    bool capEnd = false;
    SurfaceOutputOptions output;
};

enum class SweepProfileKind : uint8_t {
    Rail,
    Circle,
    Rectangle,
    Ribbon,
};

struct SweepRailProfile {
    CurveRailSource rail;
    CurveRailSamplingPolicy sampling;
};

struct SweepCircleProfile {
    float radius = 0.5f;
    size_t segments = 16u;
};

struct SweepRectangleProfile {
    float width = 1.0f;
    float height = 1.0f;
    size_t widthSubdivisions = 1u;
    size_t heightSubdivisions = 1u;
};

struct SweepRibbonProfile {
    float width = 1.0f;
    size_t subdivisions = 1u;
};

struct SweepProfile {
    using Value = std::variant<SweepRailProfile,
                               SweepCircleProfile,
                               SweepRectangleProfile,
                               SweepRibbonProfile>;

    Value value = SweepCircleProfile{};

    SweepProfileKind Kind() const noexcept {
        if (std::holds_alternative<SweepRailProfile>(value))
            return SweepProfileKind::Rail;
        if (std::holds_alternative<SweepRectangleProfile>(value))
            return SweepProfileKind::Rectangle;
        if (std::holds_alternative<SweepRibbonProfile>(value))
            return SweepProfileKind::Ribbon;
        return SweepProfileKind::Circle;
    }
};

enum class SweepFrameMode : uint8_t {
    ParallelTransport,
};

struct SweepRequest {
    CurveRailSource path;
    CurveRailSamplingPolicy pathSampling;
    SweepProfile profile;
    Vec3 initialUp = {0.0f, 1.0f, 0.0f};
    SweepFrameMode frameMode = SweepFrameMode::ParallelTransport;
    float twistDegrees = 0.0f;
    float startScale = 1.0f;
    float endScale = 1.0f;
    bool capStart = true;
    bool capEnd = true;
    bool weldClosedPath = true;
    SurfaceOutputOptions output;
};

struct ExtrudeCurveRequest {
    CurveRailSource profile;
    CurveRailSamplingPolicy profileSampling;
    Vec3 direction = {0.0f, 0.0f, 1.0f};
    float distance = 1.0f;
    size_t sideSubdivisions = 1u;
    bool capStart = true;
    bool capEnd = true;
    SurfaceOutputOptions output;
};

enum class PatchBoundaryKind : uint8_t {
    ClosedRail,
    FourSides,
};

enum class PatchTopologyMode : uint8_t {
    Automatic,
    Triangulated,
    RectangularQuads,
};

enum class PatchParameterizationMode : uint8_t {
    Automatic,
    BestFitPlane,
    ReferencePlane,
    HarmonicDisk,
};

enum class PatchFairingMode : uint8_t {
    None,
    Membrane,
    ThinPlate,
    MembraneAndBending,
};

enum class PatchConstraintFalloffMode : uint8_t {
    Linear,
    SmoothStep,
    SmootherStep,
};

struct PatchSideRequest {
    CurveRailSource rail;
    bool reverse = false;
};

struct PatchClosedBoundaryRequest {
    CurveRailSource rail;
    CurveRailSamplingPolicy sampling;
    std::optional<std::array<float, 4>> corners;
};

struct PatchFourSideBoundaryRequest {
    std::array<PatchSideRequest, 4> sides;
};

struct PatchBoundaryRequest {
    using Value = std::variant<PatchClosedBoundaryRequest,
                               PatchFourSideBoundaryRequest>;

    Value value = PatchClosedBoundaryRequest{};

    PatchBoundaryKind Kind() const noexcept {
        return std::holds_alternative<PatchFourSideBoundaryRequest>(value)
            ? PatchBoundaryKind::FourSides
            : PatchBoundaryKind::ClosedRail;
    }
};

struct PatchReferencePlane {
    Vec3 origin = {0.0f, 0.0f, 0.0f};
    Vec3 normal = {0.0f, 0.0f, 1.0f};
    Vec3 xAxis = {1.0f, 0.0f, 0.0f};
};

struct PatchResolutionOptions {
    float targetEdgeLength = 0.0f;
    size_t maxInteriorPoints = 10000u;
    size_t uSegments = 16u;
    size_t vSegments = 16u;
};

struct PatchFairingOptions {
    PatchFairingMode mode = PatchFairingMode::ThinPlate;
    float membraneWeight = 0.1f;
    float bendingWeight = 1.0f;
};

struct PatchPositionConstraint {
    Vec2 uv = {0.5f, 0.5f};
    Vec3 position = {0.0f, 0.0f, 0.0f};
    float weight = 1.0f;
    bool hard = true;
    float radius = 0.0f;
    PatchConstraintFalloffMode falloff = PatchConstraintFalloffMode::SmoothStep;
};

struct PatchRequest {
    PatchBoundaryRequest boundary;
    PatchTopologyMode topology = PatchTopologyMode::Automatic;
    PatchParameterizationMode parameterization = PatchParameterizationMode::Automatic;
    std::optional<PatchReferencePlane> referencePlane;
    PatchResolutionOptions resolution;
    PatchFairingOptions fairing;
    std::vector<PatchPositionConstraint> positionConstraints;
    SurfaceOutputOptions output;
};

struct IndexedMeshData {
    std::vector<Vec3> points;
    std::vector<std::vector<uint32_t>> faces;
    std::vector<std::vector<Vec2>> faceVaryingUVs;
    std::vector<std::vector<Vec3>> faceVaryingNormals;
};

struct SurfaceSourceEvidence {
    CurveRailSourceKind kind = CurveRailSourceKind::Inline;
    std::string sourceId;
    std::string sourceRevision;
    std::string valueHash;
    size_t resolvedSampleCount = 0u;
};

struct SurfaceTopologyEvidence {
    size_t vertexCount = 0u;
    size_t edgeCount = 0u;
    size_t faceCount = 0u;
    size_t quadCount = 0u;
    size_t triangleCount = 0u;
    size_t boundaryLoopCount = 0u;
    size_t connectedShellCount = 0u;
    bool manifold = false;
    bool consistentlyWound = false;
};

struct SurfaceFaceRegion {
    std::string name;
    std::vector<uint32_t> faceIndices;
};

struct ResolvedLoftSection {
    bool reverse = false;
    size_t seamOffset = 0u;
};

struct ResolvedSweepAttachment {
    bool pathReversed = false;
    bool leadInTrimmed = false;
    bool profileWindingReversed = false;
    Vec3 pathAttachment = {0.0f, 0.0f, 0.0f};
    Vec3 profileCenter = {0.0f, 0.0f, 0.0f};
    Vec3 transportedOffset = {0.0f, 0.0f, 0.0f};
};

struct PatchEvidence {
    PatchTopologyMode resolvedTopology = PatchTopologyMode::Triangulated;
    PatchParameterizationMode resolvedParameterization = PatchParameterizationMode::BestFitPlane;
    size_t boundarySampleCount = 0u;
    size_t interiorVertexCount = 0u;
    size_t resolvedConstraintCount = 0u;
    size_t solveIterations = 0u;
    bool converged = true;
    double energyBefore = 0.0;
    double energyAfter = 0.0;
    double maximumBoundaryDeviation = 0.0;
    double maximumConstraintDeviation = 0.0;
    double minimumTriangleAngleDegrees = 0.0;
    double maximumTriangleAspectRatio = 0.0;
    size_t parameterFoldoverCount = 0u;
};

struct SurfacePerformanceEvidence {
    double resolveMilliseconds = 0.0;
    double sampleMilliseconds = 0.0;
    double emitMilliseconds = 0.0;
    double validateMilliseconds = 0.0;
    double previewReplacementMilliseconds = 0.0;
    double publicationMilliseconds = 0.0;
};

struct SurfaceModelingEvidence {
    std::vector<SurfaceSourceEvidence> sources;
    SurfaceTopologyEvidence topology;
    std::vector<SurfaceFaceRegion> regions;
    std::vector<ResolvedLoftSection> resolvedSections;
    std::optional<ResolvedRevolveAxis> resolvedRevolveAxis;
    std::optional<ResolvedSweepAttachment> resolvedSweepAttachment;
    std::optional<PatchEvidence> patch;
    size_t poleCount = 0u;
    bool geometricSeamWelded = false;
    bool uvSeamAuthored = false;
    SurfacePerformanceEvidence performance;
    std::vector<SurfaceDiagnostic> diagnostics;
};

struct SurfaceGenerationResult {
    bool success = false;
    IndexedMeshData mesh;
    SurfaceModelingEvidence evidence;
};

} // namespace clay::surface_modeling
