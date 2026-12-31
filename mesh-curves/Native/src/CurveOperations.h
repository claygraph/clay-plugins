#pragma once

#include "CurveMath.h"

#include <clay_ext/clay_ext.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace clay::curves {

struct CurveError {
    std::string code;
    std::string path;
    std::string message;
};

struct CurvesHotState {
    // CurveTool preferences
    bool editing = false;
    int32_t createMode = 1;           // 0 = Primitive, 1 = Draw
    int32_t drawInterpolation = 1;    // 0 = Linear, 1 = CatmullRom, 2 = NativeBezier
    bool drawClosed = false;
    bool snapToSurface = true;
    int32_t primitiveType = 0;
    int32_t primitivePlane = 1;       // 0 = XY, 1 = XZ, 2 = YZ
    float primitiveRadius = 100.0f;
    float primitiveInnerRadius = 50.0f;
    float primitiveWidth = 200.0f;
    float primitiveHeight = 150.0f;
    float primitiveCornerRadius = 50.0f;
    float primitiveStartAngleDeg = 0.0f;
    float primitiveSweepAngleDeg = 180.0f;
    float primitiveTurns = 3.0f;
    int32_t primitiveDivisions = 32;
    int32_t primitiveCornerDivisions = 6;
    int32_t primitiveSides = 6;
    int32_t primitiveStarPoints = 5;

    // CurveResampleTool preferences
    bool resampleEnabled = true;
    int32_t resampleMethod = 0;       // 0 = Count, 1 = Density
    int32_t resampleCount = 16;
    float resampleDensity = 1.0f;
    bool smoothEnabled = false;
    int32_t smoothIterations = 2;
    int32_t resampleInterpolation = 1;
};

CurvesHotState GetCurvesHotState() noexcept;
void SetCurvesHotState(const CurvesHotState& state) noexcept;

// Plans contain only native USD CVs; Bezier anchors occur at indices 0, 3, 6, ...
bool ValidateCurveTopology(size_t count, InterpolationType type, bool closed) noexcept;

bool BuildCurveConversionPlan(const CurveStateData& curve,
                              InterpolationType type,
                              std::vector<Vec3>& points,
                              std::string* error = nullptr);

bool BuildCurveInsertionPlan(const CurveStateData& curve,
                             float parameter,
                             Vec3 worldPosition,
                             std::vector<Vec3>& points,
                             int& insertedIndex,
                             std::string* error = nullptr);

bool BuildCurveRemovalPlan(const CurveStateData& curve,
                           int index,
                           std::vector<Vec3>& points,
                           std::string* error = nullptr);

bool BuildCurveClosurePlan(const CurveStateData& curve,
                           bool targetStart,
                           std::vector<Vec3>& points,
                           std::string* error = nullptr);

bool BuildCurveSmoothTangentsPlan(const CurveStateData& curve,
                                  const std::vector<int>& handleIndices,
                                  std::vector<Vec3>& points,
                                  std::string* error = nullptr);

enum class CurveResampleMode : uint8_t {
    None = 0,
    Count = 1,
    Density = 2,
};

struct CurveResampleOptions {
    CurveResampleMode mode = CurveResampleMode::Count;
    size_t count = 16u;
    float density = 1.0f;
    int smoothIterations = 0;
};

struct CurveResamplePlan {
    std::vector<Vec3> localPoints;
};

bool BuildCurveResamplePlan(const CurveStateData& curve,
                            const CurveResampleOptions& options,
                            InterpolationType interpolation,
                            CurveResamplePlan& output,
                            std::string* error = nullptr);

struct MeshEdgeEndpoint {
    uint32_t edgeId = 0u;
    uint32_t a = 0u;
    uint32_t b = 0u;
};

struct MeshEdgeCurvePath {
    std::vector<uint32_t> vertices;
    bool closed = false;
};

bool BuildMeshEdgeCurvePaths(const std::vector<MeshEdgeEndpoint>& edgeEndpoints,
                             std::vector<MeshEdgeCurvePath>& output,
                             std::string* error = nullptr);

// Canonical Host ABI 1.0 clay::ext::Scene + clay::ext::Curves read/write/preview/preflight helpers
bool ReadCurveFromScene(const clay::ext::HostContext& host,
                        ClayCommandContext* ctx,
                        const std::string& primPath,
                        CurveStateData& outCurve,
                        bool* outPrimExists = nullptr,
                        bool* outIsCurve = nullptr);

bool WriteCurveToScene(const clay::ext::HostContext& host,
                       ClayCommandContext* ctx,
                       const std::string& primPath,
                       const CurveStateData& curve,
                       std::string* outError = nullptr);

bool PreviewCurveInScene(const clay::ext::HostContext& host,
                         ClayCommandContext* ctx,
                         const std::string& primPath,
                         const CurveStateData& curve,
                         std::string* outError = nullptr);

bool ClearCurvePreviewInScene(const clay::ext::HostContext& host,
                              ClayCommandContext* ctx,
                              const std::string& primPath);

bool PreflightCurveEditSite(const clay::ext::HostContext& host,
                            ClayCommandContext* ctx,
                            const std::string& primPath,
                            bool topologyChanged,
                            const std::string& errorPath,
                            CurveError& outError);

} // namespace clay::curves
