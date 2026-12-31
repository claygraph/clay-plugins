#include "tool/RetopoTool.h"

#include "RetopoJson.h"
#include "RetopoMeshCommands.h"
#include "RetopoPreviewHelpers.h"
#include "meshing/RetopoFieldGuidedSolver.h"
#include "meshing/RetopoTopology.h"
#include "tool/RetopoBoundaryConstraints.h"
#include "tool/RetopoConstants.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoSliceBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace clay::retopo {
namespace {

using clay::ext::ActionModalHost;
using clay::ext::HostContext;
using clay::ext::HotkeyHintSpec;
using clay::ext::OverlayDrawer;
using clay::ext::PrimRevisionSnapshot;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::Spatial;
using clay::ext::SymmetrySettings;
using clay::ext::ToolHost;
using clay::ext::ToolOptionValue;
using clay::ext::ToolsRegistry;
using clay::ext::UiBuilder;
using clay::ext::VariantValue;
using clay::ext::ViewportToolSpec;

constexpr float kRetopoBaseClipDepthBias = 0.0006f;
constexpr const char* kRetopoBakedChannel = "mesh.retopo.baked";
constexpr const char* kRetopoPreviewChannel = "mesh.retopo.preview";
constexpr const char* kRetopoGuidesChannel = "mesh.retopo.guides";
constexpr const char* kRetopoOverlayChannel = "mesh.retopo.overlay";
constexpr const char* kRetopoSuppressedPatchMarkerChannel =
    "mesh.retopo.suppressedPatchMarkers";
constexpr const char* kRetopoSymmetryChannel = "mesh.retopo.symmetry";
constexpr const char* kRetopoSliceOverlayChannel = "mesh.retopo.sliceOverlay";
constexpr const char* kRetopoDensityChannel = "mesh.retopo.density";
constexpr const char* kRetopoMarqueeChannel = "mesh.retopo.marquee";
constexpr float kRetopoSuppressedPatchPickPixels = 26.0f;
constexpr float kRetopoPickNearDepth = 0.01f;

// Theme colors matching Clay Graph NeuRetro palette (Theme.cpp).
constexpr Color4 kThemeInfoBorder{0.569f, 0.941f, 0.753f, 0.72f};
constexpr Color4 kThemeWarningBorder{0.969f, 0.784f, 0.373f, 0.72f};
constexpr Color4 kThemeErrorBorder{1.000f, 0.604f, 0.482f, 0.72f};
constexpr Color4 kThemeTextDim{0.725f, 0.678f, 0.604f, 1.00f};
constexpr Color4 kThemeUiAccent{0.847f, 0.737f, 0.478f, 1.00f};

constexpr ColorRGBA8 kDensityPanelBg{36, 33, 28, 255};
constexpr ColorRGBA8 kDensityBorder{240, 228, 208, 46};
constexpr ColorRGBA8 kDensityText{240, 228, 208, 255};
constexpr ColorRGBA8 kDensityTrack{185, 173, 154, 255};
constexpr ColorRGBA8 kDensitySelected{145, 240, 192, 255};

enum class RetopoMsgMode {
    Info = 0,
    Warning = 1,
    Error = 2,
};

ToolOptionValue MakeLabelOption(std::string id, std::string label, std::string value = {}) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_LABEL;
    o.stringValue = std::move(value);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

ToolOptionValue MakeToggleOption(std::string id, std::string label, bool val, std::string tooltip = {}) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = val;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

ToolOptionValue MakeEnumOption(std::string id,
                               std::string label,
                               std::string val,
                               std::vector<std::string> choices,
                               bool segmented = false,
                               std::string tooltip = {}) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_ENUM;
    o.stringValue = std::move(val);
    o.enumOptions = std::move(choices);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_NO_PERSIST |
                    (segmented ? CLAY_TOOL_OPT_FLAG_SEGMENTED : 0u);
    return o;
}

ToolOptionValue MakeButtonOption(std::string id,
                                 std::string label,
                                 bool enabled = true,
                                 std::string tooltip = {}) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_BUTTON;
    o.enabled = enabled;
    o.tooltip = std::move(tooltip);
    o.optionFlags = CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

ToolOptionValue MakeFloatOption(std::string id,
                                std::string label,
                                float value,
                                float defaultValue,
                                float step,
                                std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.defaultValue = defaultValue;
    o.dragSpeed = step;
    o.minValue = -1.0e9f;
    o.maxValue = 1.0e9f;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                    CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN |
                    CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX |
                    CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

ToolOptionValue MakeIntDragOption(std::string id,
                                  std::string label,
                                  int value,
                                  int minVal,
                                  int maxVal,
                                  int defaultVal,
                                  float speed,
                                  std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_INT;
    o.intValue = value;
    o.minValue = static_cast<float>(minVal);
    o.maxValue = static_cast<float>(maxVal);
    o.defaultValue = static_cast<float>(defaultVal);
    o.dragSpeed = speed;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

bool IsRetopoDefinitionPrimPath(const Scene& scene, const std::string& path) {
    if (path.empty())
        return false;
    if (auto handle = scene.FindPrim(nullptr, path.c_str()); handle) {
        if (auto typeId = scene.GetPrimTypeId(nullptr, handle.Value());
            typeId && typeId.Value() == "mesh.retopoDefinition") {
            return true;
        }
    }
    auto usdType = scene.GetPrimUsdTypeName(nullptr, path.c_str());
    return usdType && usdType.Value() == "ClayRetopoDefinition";
}

bool IsMeshPrimPath(const Scene& scene, const std::string& path) {
    if (path.empty())
        return false;
    auto handle = scene.FindPrim(nullptr, path.c_str());
    if (!handle)
        return false;
    auto typeId = scene.GetPrimTypeId(nullptr, handle.Value());
    return typeId && typeId.Value() == "mesh";
}

bool HasRetopoBakeSubset(const Scene& scene,
                         const std::string& meshPath,
                         const std::string& definitionId) {
    if (meshPath.empty() || definitionId.empty())
        return false;
    const std::string subsetPath = meshPath + "/" + RetopoBakeSubsetName(definitionId);
    if (scene.FindPrim(nullptr, subsetPath.c_str()))
        return true;
    auto usdType = scene.GetPrimUsdTypeName(nullptr, subsetPath.c_str());
    return usdType && usdType.Value() == "GeomSubset";
}

bool ReadPrimLocalVisibility(const Scene& scene, const std::string& primPath) {
    if (auto vis = scene.ReadAttribute(nullptr, primPath.c_str(), "visibility");
        vis && (vis.Value().Type() == CLAY_VAL_TOKEN || vis.Value().Type() == CLAY_VAL_STRING)) {
        return vis.Value().AsString() != "invisible";
    }
    return true;
}

std::string ParentPrimPathOf(const std::string& path) {
    if (path.size() <= 1u || path.front() != '/')
        return "/";
    const size_t slash = path.find_last_of('/');
    if (slash == std::string::npos || slash == 0u)
        return "/";
    return path.substr(0u, slash);
}

std::string JoinPrimPath(const std::string& parent, const std::string& child) {
    if (parent.empty() || parent == "/")
        return "/" + child;
    return parent + "/" + child;
}

std::vector<std::string> WrapMessageLines(const std::string& message, float maxWidthPx) {
    std::vector<std::string> lines;
    if (message.empty())
        return lines;
    const size_t maxChars = static_cast<size_t>(
        std::max(14, static_cast<int>((maxWidthPx - 28.0f) / 9.2f)));

    size_t pos = 0;
    while (pos <= message.size()) {
        size_t nl = message.find('\n', pos);
        if (nl == std::string::npos)
            nl = message.size();
        const std::string para = message.substr(pos, nl - pos);
        if (para.empty()) {
            lines.emplace_back();
        } else {
            size_t start = 0;
            while (start < para.size()) {
                while (start < para.size() && para[start] == ' ')
                    ++start;
                if (start >= para.size())
                    break;
                if (para.size() - start <= maxChars) {
                    lines.push_back(para.substr(start));
                    break;
                }
                size_t split = para.rfind(' ', start + maxChars);
                if (split == std::string::npos || split <= start)
                    split = start + maxChars;
                lines.push_back(para.substr(start, split - start));
                start = split;
            }
        }
        if (nl == message.size())
            break;
        pos = nl + 1u;
    }
    return lines;
}

void DrawRetopoMessageBox(const UiBuilder& ui,
                          const char* id,
                          const std::string& message,
                          RetopoMsgMode mode,
                          float /*availWidth*/) {
    if (!id || message.empty())
        return;
    ClayStatusSeverity severity = CLAY_SEVERITY_INFO;
    if (mode == RetopoMsgMode::Warning)
        severity = CLAY_SEVERITY_WARNING;
    else if (mode == RetopoMsgMode::Error)
        severity = CLAY_SEVERITY_ERROR;
    ui.DrawMessageBox(id, message.c_str(), severity);
}

void ResolveRetopoBakeBindingsFromMesh(RetopoMeshBuildResult& result,
                                       const RetopoMeshIndex& mesh) {
    if (!mesh.IsValid() || result.vertices.size() != result.vertexBindings.size())
        return;

    const Mat4& world = mesh.WorldTransform();
    const std::span<const float> positions = mesh.Positions();
    auto readLocal = [&](int denseVert) -> std::optional<Vec3> {
        if (denseVert < 0)
            return std::nullopt;
        const size_t o = static_cast<size_t>(denseVert) * 3u;
        if (o + 2u >= positions.size())
            return std::nullopt;
        return Vec3{positions[o], positions[o + 1u], positions[o + 2u]};
    };

    for (size_t i = 0; i < result.vertexBindings.size(); ++i) {
        const RetopoMeshVertexBinding& binding = result.vertexBindings[i];
        std::optional<Vec3> local;
        if (binding.existingVertex.IsValid()) {
            if (const auto dv = mesh.DenseVertex(binding.existingVertex))
                local = readLocal(*dv);
        } else if (binding.boundaryEdge.IsValid()) {
            if (const auto edge = mesh.EdgeVerticesDense(static_cast<int>(binding.boundaryEdge.value))) {
                const auto a = readLocal(edge->first);
                const auto b = readLocal(edge->second);
                if (a && b)
                    local = Lerp(*a, *b, std::clamp(binding.boundaryEdgeT, 0.0f, 1.0f));
            }
        }
        if (local)
            result.vertices[i] = world.TransformPoint(*local);
    }
}

void AppendUniquePoint(std::vector<Vec3>& points, Vec3 point, float epsilon) {
    const float epsilonSqr = epsilon * epsilon;
    for (Vec3 existing : points) {
        if (DistanceSq(existing, point) <= epsilonSqr)
            return;
    }
    points.push_back(point);
}

void AppendSymmetryGuideSegment(std::vector<Vec3>& lineVerts,
                                std::vector<ColorRGBA8>& lineColors,
                                Vec3 a,
                                Vec3 b,
                                ColorRGBA8 color,
                                float epsilon) {
    if (DistanceSq(a, b) <= epsilon * epsilon)
        return;
    lineVerts.push_back(a);
    lineVerts.push_back(b);
    lineColors.push_back(color);
    lineColors.push_back(color);
}

float SymmetryAxisCoordinate(Vec3 point, RetopoSymmetryAxis axis) {
    switch (axis) {
    case RetopoSymmetryAxis::Y: return point.y;
    case RetopoSymmetryAxis::Z: return point.z;
    case RetopoSymmetryAxis::X:
    default: return point.x;
    }
}

void SetSymmetryAxisRange(BoundingBox3& bounds,
                          RetopoSymmetryAxis axis,
                          float minValue,
                          float maxValue) {
    switch (axis) {
    case RetopoSymmetryAxis::Y:
        bounds.min.y = minValue;
        bounds.max.y = maxValue;
        break;
    case RetopoSymmetryAxis::Z:
        bounds.min.z = minValue;
        bounds.max.z = maxValue;
        break;
    case RetopoSymmetryAxis::X:
    default:
        bounds.min.x = minValue;
        bounds.max.x = maxValue;
        break;
    }
}

std::optional<BoundingBox3> BuildSymmetryGuideSlabBounds(
    BoundingBox3 worldBounds,
    const RetopoSymmetrySettings& symmetry,
    float planeEpsilon) {
    if (!worldBounds.IsValid())
        return std::nullopt;
    const auto axis = symmetry.axis;
    BoundingBox3 localBounds = TransformBoundingBox(symmetry.worldToLocal, worldBounds);
    planeEpsilon *= symmetry.worldToLocal.Transpose()
                        .TransformVector(RetopoSymmetryPlaneNormal(axis))
                        .Length();
    const float minAxis = SymmetryAxisCoordinate(localBounds.min, axis);
    const float maxAxis = SymmetryAxisCoordinate(localBounds.max, axis);
    const float slabMin = std::max(minAxis, -planeEpsilon);
    const float slabMax = std::min(maxAxis, planeEpsilon);
    if (slabMin > slabMax)
        return std::nullopt;
    SetSymmetryAxisRange(localBounds, axis, slabMin, slabMax);
    return TransformBoundingBox(symmetry.localToWorld, localBounds);
}

void AppendFaceSymmetryContour(std::span<const Vec3> faceWorldPoints,
                               const RetopoSymmetrySettings& symmetry,
                               float planeEpsilon,
                               std::vector<Vec3>& lineVerts,
                               std::vector<ColorRGBA8>& lineColors) {
    if (faceWorldPoints.size() < 2u)
        return;

    const Vec3 planeNormal = RetopoSymmetryPlaneNormal(symmetry);
    const Vec3 planeOrigin = symmetry.localToWorld.GetTranslation();
    std::vector<Vec3> crossings;
    crossings.reserve(faceWorldPoints.size());

    const ColorRGBA8 color = kCurveColor;
    for (size_t i = 0; i < faceWorldPoints.size(); ++i) {
        const Vec3 a = faceWorldPoints[i];
        const Vec3 b = faceWorldPoints[(i + 1u) % faceWorldPoints.size()];
        const float da = planeNormal.Dot(a - planeOrigin);
        const float db = planeNormal.Dot(b - planeOrigin);
        const bool aOnPlane = std::abs(da) <= planeEpsilon;
        const bool bOnPlane = std::abs(db) <= planeEpsilon;

        if (aOnPlane && bOnPlane) {
            AppendSymmetryGuideSegment(lineVerts, lineColors, a, b, color, planeEpsilon);
            continue;
        }
        if (aOnPlane) {
            AppendUniquePoint(crossings, a, planeEpsilon);
            continue;
        }
        if (bOnPlane) {
            AppendUniquePoint(crossings, b, planeEpsilon);
            continue;
        }
        if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f)) {
            const float t = da / (da - db);
            AppendUniquePoint(crossings, a + (b - a) * t, planeEpsilon);
        }
    }

    if (crossings.size() < 2u)
        return;

    size_t bestA = 0u;
    size_t bestB = 1u;
    float bestDistanceSqr = DistanceSq(crossings[0], crossings[1]);
    for (size_t i = 0; i < crossings.size(); ++i) {
        for (size_t j = i + 1u; j < crossings.size(); ++j) {
            const float distanceSqr = DistanceSq(crossings[i], crossings[j]);
            if (distanceSqr > bestDistanceSqr) {
                bestDistanceSqr = distanceSqr;
                bestA = i;
                bestB = j;
            }
        }
    }
    AppendSymmetryGuideSegment(
        lineVerts, lineColors, crossings[bestA], crossings[bestB], color, planeEpsilon);
}

void AppendMeshSymmetryContour(const RetopoMeshIndex& mesh,
                               const RetopoSymmetrySettings& symmetry,
                               const BoundingBox3& worldBounds,
                               float planeEpsilon,
                               std::vector<Vec3>& lineVerts,
                               std::vector<ColorRGBA8>& lineColors) {
    if (!mesh.IsValid() || mesh.FaceCount() == 0u)
        return;

    if (worldBounds.IsValid()) {
        const std::optional<BoundingBox3> worldSlab =
            BuildSymmetryGuideSlabBounds(worldBounds, symmetry, std::max(planeEpsilon, 1.0e-5f));
        if (!worldSlab)
            return;
    }

    const Mat4& worldTransform = mesh.WorldTransform();
    const std::span<const float> positions = mesh.Positions();
    const Vec3 planeNormal = RetopoSymmetryPlaneNormal(symmetry);
    const Vec3 planeOrigin = symmetry.localToWorld.GetTranslation();

    std::vector<Vec3> faceWorldPoints;
    for (size_t faceIndex = 0; faceIndex < mesh.FaceCount(); ++faceIndex) {
        const std::span<const int> face = mesh.FaceVerticesDense(static_cast<int>(faceIndex));
        if (face.size() < 2u)
            continue;

        faceWorldPoints.clear();
        faceWorldPoints.reserve(face.size());
        float minSigned = std::numeric_limits<float>::max();
        float maxSigned = std::numeric_limits<float>::lowest();
        bool completeFace = true;
        for (int vertex : face) {
            const size_t o = static_cast<size_t>(vertex) * 3u;
            if (vertex < 0 || o + 2u >= positions.size()) {
                completeFace = false;
                break;
            }
            const Vec3 wp = worldTransform.TransformPoint(
                {positions[o], positions[o + 1u], positions[o + 2u]});
            const float d = planeNormal.Dot(wp - planeOrigin);
            minSigned = std::min(minSigned, d);
            maxSigned = std::max(maxSigned, d);
            faceWorldPoints.push_back(wp);
        }
        if (!completeFace || minSigned > planeEpsilon || maxSigned < -planeEpsilon)
            continue;

        AppendFaceSymmetryContour(faceWorldPoints, symmetry, planeEpsilon, lineVerts, lineColors);
    }
}

bool PointInScreenTriangle(Vec2 point, Vec2 a, Vec2 b, Vec2 c) {
    const float area = Cross2D(a, b, c);
    if (std::abs(area) <= 1.0e-5f)
        return false;

    float edge0 = Cross2D(b, c, point);
    float edge1 = Cross2D(c, a, point);
    float edge2 = Cross2D(a, b, point);
    if (area < 0.0f) {
        edge0 = -edge0;
        edge1 = -edge1;
        edge2 = -edge2;
    }

    constexpr float kTrianglePickPixelTolerance = 1.0f;
    const float maxEdgeLength =
        std::max({(b - a).Length(), (c - b).Length(), (a - c).Length()});
    const float tolerance = -kTrianglePickPixelTolerance * std::max(maxEdgeLength, 1.0f);
    return edge0 >= tolerance && edge1 >= tolerance && edge2 >= tolerance;
}

float ProjectorDepth(const SelectionProjector& projector, Vec3 point) {
    return (point - projector.camPos).Dot(projector.camForward);
}

Vec3 IntersectAtPickNearDepth(Vec3 a, Vec3 b, float depthA, float depthB) {
    const float denominator = depthB - depthA;
    if (std::abs(denominator) <= 1.0e-8f)
        return a;
    const float t = std::clamp((kRetopoPickNearDepth - depthA) / denominator, 0.0f, 1.0f);
    return a + (b - a) * t;
}

size_t ClipTriangleToPickNearPlane(const SelectionProjector& projector,
                                   Vec3 a,
                                   Vec3 b,
                                   Vec3 c,
                                   std::array<Vec3, 4>& clipped) {
    const std::array<Vec3, 3> input{a, b, c};
    const std::array<float, 3> depths{
        ProjectorDepth(projector, a),
        ProjectorDepth(projector, b),
        ProjectorDepth(projector, c),
    };

    size_t count = 0;
    for (size_t i = 0; i < input.size(); ++i) {
        const size_t next = (i + 1u) % input.size();
        const bool currentInside = depths[i] >= kRetopoPickNearDepth;
        const bool nextInside = depths[next] >= kRetopoPickNearDepth;
        if (currentInside)
            clipped[count++] = input[i];
        if (currentInside != nextInside) {
            clipped[count++] =
                IntersectAtPickNearDepth(input[i], input[next], depths[i], depths[next]);
        }
    }
    return count;
}

bool ProjectedTriangleContainsPoint(Vec2 point,
                                    const SelectionProjector& projector,
                                    Vec3 a,
                                    Vec3 b,
                                    Vec3 c) {
    std::array<Vec3, 4> clipped{};
    const size_t clippedCount = ClipTriangleToPickNearPlane(projector, a, b, c, clipped);
    if (clippedCount < 3u)
        return false;

    std::array<Vec2, 4> screen{};
    for (size_t i = 0; i < clippedCount; ++i)
        screen[i] = projector.ToScreen(clipped[i]);

    for (size_t i = 1u; i + 1u < clippedCount; ++i) {
        if (PointInScreenTriangle(point, screen[0], screen[i], screen[i + 1u]))
            return true;
    }
    return false;
}

void AppendUniqueBoundaryPoint(std::vector<Vec3>& points, Vec3 point) {
    if (!points.empty() && DistanceSq(points.back(), point) <= 1.0e-10f)
        return;
    points.push_back(point);
}

bool BuildPatchWorldBoundary(MeshingGuideView guides,
                             const PatchFace& face,
                             std::vector<Vec3>& boundary) {
    boundary.clear();
    if (face.anchors.empty() || face.segments.size() != face.anchors.size())
        return false;

    boundary.reserve(face.segments.size() * 4u);
    for (size_t i = 0; i < face.segments.size(); ++i) {
        const Segment* segment = FindSegment(guides, face.segments[i]);
        if (!segment || segment->renderPoints.size() < 2u)
            return false;

        const int fromAnchor = face.anchors[i];
        const int toAnchor = face.anchors[(i + 1u) % face.anchors.size()];
        const bool selfLoop =
            segment->closed && segment->anchorA == fromAnchor && segment->anchorB == fromAnchor;
        const bool forward = segment->anchorA == fromAnchor && segment->anchorB == toAnchor;
        const bool backward = segment->anchorB == fromAnchor && segment->anchorA == toAnchor;

        if (selfLoop || forward) {
            for (Vec3 point : segment->renderPoints)
                AppendUniqueBoundaryPoint(boundary, point);
        } else if (backward) {
            for (auto it = segment->renderPoints.rbegin(); it != segment->renderPoints.rend(); ++it)
                AppendUniqueBoundaryPoint(boundary, *it);
        } else {
            return false;
        }
    }

    if (boundary.size() >= 2u && DistanceSq(boundary.front(), boundary.back()) <= 1.0e-10f)
        boundary.pop_back();
    return boundary.size() >= 3u;
}

bool ProjectPatchBoundary(const std::vector<Vec3>& worldBoundary,
                          const SelectionProjector& projector,
                          std::vector<Vec2>& screenBoundary) {
    screenBoundary.clear();
    screenBoundary.reserve(worldBoundary.size());
    for (Vec3 point : worldBoundary) {
        if (ProjectorDepth(projector, point) < kRetopoPickNearDepth)
            return false;
        screenBoundary.push_back(projector.ToScreen(point));
    }
    return screenBoundary.size() >= 3u;
}

bool PointInScreenPolygon(Vec2 point, const std::vector<Vec2>& polygon) {
    bool inside = false;
    for (size_t i = 0u, j = polygon.size() - 1u; i < polygon.size(); j = i++) {
        const Vec2 a = polygon[i];
        const Vec2 b = polygon[j];
        const float dy = b.y - a.y;
        if (std::abs(dy) <= 1.0e-6f)
            continue;
        if (((a.y > point.y) != (b.y > point.y)) &&
            point.x < (b.x - a.x) * (point.y - a.y) / dy + a.x) {
            inside = !inside;
        }
    }
    return inside;
}

thread_local const ActionModalHost* g_activeModalHost = nullptr;

ClaySymmetryAxis ToHostSymmetryAxis(RetopoSymmetryAxis axis) noexcept {
    switch (axis) {
    case RetopoSymmetryAxis::Y: return CLAY_SYMMETRY_AXIS_Y;
    case RetopoSymmetryAxis::Z: return CLAY_SYMMETRY_AXIS_Z;
    case RetopoSymmetryAxis::X:
    default: return CLAY_SYMMETRY_AXIS_X;
    }
}

RetopoSymmetryAxis FromHostSymmetryAxis(ClaySymmetryAxis axis) noexcept {
    switch (axis) {
    case CLAY_SYMMETRY_AXIS_Y: return RetopoSymmetryAxis::Y;
    case CLAY_SYMMETRY_AXIS_Z: return RetopoSymmetryAxis::Z;
    case CLAY_SYMMETRY_AXIS_X:
    default: return RetopoSymmetryAxis::X;
    }
}

} // namespace

RetopoTool::RetopoTool()
    : guides_(settings_)
    , strokes_(settings_)
    , edits_(settings_) {
    const std::string& saved = GetRetopoHost().hotStateJson;
    if (!saved.empty()) {
        std::string ignoreErr;
        (void)DeserializeHotStateJson(saved, ignoreErr);
    }
}

RetopoTool::~RetopoTool() {
    auto& host = GetRetopoHost();
    if (host.activeTool == this)
        host.activeTool = nullptr;
}

void RetopoTool::SyncHostSymmetryFromTool() const {
    const Spatial spatial = GetRetopoHost().Spatial();
    if (!spatial.Available())
        return;
    SymmetrySettings hostSym;
    if (auto current = spatial.GetSymmetrySettings(); current)
        hostSym = current.Value();
    hostSym.enabled = symmetry_.enabled;
    hostSym.axis = ToHostSymmetryAxis(symmetry_.axis);
    hostSym.pivotWorld = symmetry_.localToWorld.GetTranslation();
    (void)spatial.SetSymmetrySettings(nullptr, hostSym);
}

void RetopoTool::PullHostSymmetryIntoTool() {
    const Spatial spatial = GetRetopoHost().Spatial();
    if (!spatial.Available())
        return;
    if (auto current = spatial.GetSymmetrySettings(); current) {
        const SymmetrySettings& hostSym = current.Value();
        if (hostSym.enabled) {
            symmetry_.enabled = true;
            symmetry_.axis = FromHostSymmetryAxis(hostSym.axis);
        }
    }
}

void RetopoTool::CacheHotState() const {
    GetRetopoHost().hotStateJson = SerializeHotStateJson();
}

std::string RetopoTool::SerializeHotStateJson() const {
    Json root = Json::Object();
    root["schemaVersion"] = 1;
    root["definitionId"] = definitionId_;
    root["activeOutputMeshId"] = activeOutputMeshId_;
    root["strokeMode"] = strokeMode_ == StrokeMode::Spine ? "spine" : "path";
    root["fieldGuideMode"] =
        fieldGuideMode_ == FieldGuideMode::HardEdge ? "hard_edge" : "flow_guide";
    root["activeStrokeHardEdge"] = activeStrokeHardEdge_;

    Json s = Json::Object();
    s["sampleSpacing"] = static_cast<double>(settings_.sampleSpacing);
    s["autoSpacing"] = settings_.autoSpacing;
    s["resolutionMode"] =
        settings_.resolutionMode == RetopoResolutionMode::AdaptiveError ? "adaptive" : "uniform";
    s["surfaceError"] = static_cast<double>(settings_.surfaceError);
    s["minEdgeLength"] = static_cast<double>(settings_.minEdgeLength);
    s["maxEdgeLength"] = static_cast<double>(settings_.maxEdgeLength);
    s["solverMode"] =
        settings_.solverMode == RetopoSolverMode::FieldGuided ? "field_guided" : "manual_patch";
    s["adaptiveDensity"] = static_cast<double>(settings_.adaptiveDensity);
    s["guideStrength"] = static_cast<double>(settings_.guideStrength);
    s["snapPixels"] = static_cast<double>(settings_.snapPixels);
    s["depthBiasMultiplier"] = static_cast<double>(settings_.depthBiasMultiplier);
    root["settings"] = std::move(s);

    Json ms = Json::Object();
    ms["relaxIterations"] = meshSettings_.relaxIterations;
    ms["relaxStrength"] = static_cast<double>(meshSettings_.relaxStrength);
    root["meshSettings"] = std::move(ms);

    Json sym = Json::Object();
    sym["enabled"] = symmetry_.enabled;
    sym["axis"] = RetopoSymmetryAxisToken(symmetry_.axis);
    sym["direction"] = symmetry_.direction == RetopoSymmetryDirection::NegativeToPositive
        ? "negative_to_positive"
        : "positive_to_negative";
    root["symmetry"] = std::move(sym);

    return StringifyJson(root, false);
}

bool RetopoTool::DeserializeHotStateJson(std::string_view jsonText, std::string& outError) {
    outError.clear();
    if (jsonText.empty())
        return true;
    Json root;
    if (!ParseJson(jsonText, root, &outError) || !root.IsObject()) {
        if (outError.empty())
            outError = "Invalid retopo hot state JSON.";
        return false;
    }

    if (const Json* v = root.Get("strokeMode"); v && v->IsString()) {
        strokeMode_ = v->AsString() == "spine" ? StrokeMode::Spine : StrokeMode::Path;
    }
    if (const Json* v = root.Get("fieldGuideMode"); v && v->IsString()) {
        fieldGuideMode_ = v->AsString() == "hard_edge"
            ? FieldGuideMode::HardEdge
            : FieldGuideMode::FlowGuide;
    }
    if (const Json* v = root.Get("activeStrokeHardEdge"); v && v->IsBool()) {
        activeStrokeHardEdge_ = v->AsBool();
    }

    if (const Json* s = root.Get("settings"); s && s->IsObject()) {
        float f = 0.0f;
        if (const Json* v = s->Get("sampleSpacing"); v && DecodeFiniteFloat(*v, f) && f > 0.0f)
            settings_.sampleSpacing = f;
        if (const Json* v = s->Get("autoSpacing"); v && v->IsBool())
            settings_.autoSpacing = v->AsBool();
        if (const Json* v = s->Get("resolutionMode"); v && v->IsString()) {
            settings_.resolutionMode = v->AsString() == "adaptive"
                ? RetopoResolutionMode::AdaptiveError
                : RetopoResolutionMode::Uniform;
        }
        if (const Json* v = s->Get("surfaceError"); v && DecodeFiniteFloat(*v, f) && f > 0.0f)
            settings_.surfaceError = f;
        if (const Json* v = s->Get("minEdgeLength"); v && DecodeFiniteFloat(*v, f) && f >= 0.0f)
            settings_.minEdgeLength = f;
        if (const Json* v = s->Get("maxEdgeLength"); v && DecodeFiniteFloat(*v, f) && f >= 0.0f)
            settings_.maxEdgeLength = f;
        if (const Json* v = s->Get("solverMode"); v && v->IsString()) {
            settings_.solverMode = v->AsString() == "field_guided"
                ? RetopoSolverMode::FieldGuided
                : RetopoSolverMode::ManualPatch;
        }
        if (const Json* v = s->Get("adaptiveDensity"); v && DecodeFiniteFloat(*v, f))
            settings_.adaptiveDensity = std::clamp(f, 0.0f, 1.0f);
        if (const Json* v = s->Get("guideStrength"); v && DecodeFiniteFloat(*v, f))
            settings_.guideStrength = std::clamp(f, 0.05f, 1.0f);
        if (const Json* v = s->Get("snapPixels"); v && DecodeFiniteFloat(*v, f) && f > 0.0f)
            settings_.snapPixels = f;
        if (const Json* v = s->Get("depthBiasMultiplier"); v && DecodeFiniteFloat(*v, f))
            settings_.depthBiasMultiplier = f;
    }

    if (const Json* ms = root.Get("meshSettings"); ms && ms->IsObject()) {
        int iters = 0;
        if (const Json* v = ms->Get("relaxIterations"); v && DecodeIntValue(*v, iters))
            meshSettings_.relaxIterations = std::clamp(iters, 0, 100);
        float strength = 0.0f;
        if (const Json* v = ms->Get("relaxStrength"); v && DecodeFiniteFloat(*v, strength))
            meshSettings_.relaxStrength = strength;
    }

    if (const Json* sym = root.Get("symmetry"); sym && sym->IsObject()) {
        if (const Json* v = sym->Get("enabled"); v && v->IsBool())
            symmetry_.enabled = v->AsBool();
        if (const Json* v = sym->Get("axis"); v && v->IsString())
            symmetry_.axis = RetopoSymmetryAxisFromToken(v->AsString());
        if (const Json* v = sym->Get("direction"); v && v->IsString()) {
            symmetry_.direction = v->AsString() == "negative_to_positive"
                ? RetopoSymmetryDirection::NegativeToPositive
                : RetopoSymmetryDirection::PositiveToNegative;
        }
    }

    SyncResolutionSettingsToMesh();
    MarkMeshPreviewDirty();
    renderer_.MarkDirty();
    return true;
}

void RetopoTool::SetStatus(const ToolHost* toolHost,
                           const std::string& message,
                           ClayStatusSeverity severity) const {
    if (toolHost && toolHost->Valid())
        toolHost->SetStatus(message.c_str(), severity);
}

bool RetopoTool::ExecuteHostCommand(const ToolHost* toolHost,
                                    const char* commandId,
                                    const Json& args,
                                    Json* outResult,
                                    std::string* outError) const {
    const std::string argsJson = StringifyJson(args, false);
    if (toolHost && toolHost->Valid()) {
        std::string resStr;
        std::string errStr;
        if (!toolHost->ExecuteCommandJson(commandId, argsJson.c_str(), &resStr, &errStr)) {
            if (outError)
                *outError = errStr;
            return false;
        }
        if (outResult) {
            Json parsed;
            if (!resStr.empty() && ParseJson(resStr, parsed))
                *outResult = std::move(parsed);
            else
                *outResult = Json::Object();
        }
        return true;
    }
    if (g_activeModalHost) {
        std::string errStr;
        if (!g_activeModalHost->ExecuteCommand(commandId, argsJson.c_str(), &errStr)) {
            if (outError)
                *outError = errStr;
            return false;
        }
        if (outResult)
            *outResult = Json::Object();
        return true;
    }
    if (outError)
        *outError = "Command host unavailable.";
    return false;
}

void CloseRetopoModal(const char* modalId) noexcept {
    const auto* uiApi = GetRetopoHost().uiApi;
    if (uiApi &&
        uiApi->struct_size >= offsetof(ClayUiApi, close_action_modal) +
                                  sizeof(uiApi->close_action_modal) &&
        uiApi->close_action_modal) {
        (void)uiApi->close_action_modal(modalId);
    }
}

bool RetopoTool::DefinitionChangedExternally() const {
    if (definitionId_.empty())
        return false;
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return false;
    if (definitionMissing_)
        return IsRetopoDefinitionPrimPath(scene, definitionId_);
    if (!hasDefinitionWatch_)
        return false;
    auto rev = scene.GetPrimRevision(nullptr, definitionId_.c_str());
    if (!rev)
        return true;
    if (rev.Value().identity != definitionIdentityRev_)
        return true;
    try {
        const RetopoDefinition live = ReadRetopoDefinition(scene, nullptr, definitionId_.c_str());
        return !RetopoDefinitionsExactlyEqual(live, definition_);
    } catch (...) {
        return true;
    }
}

void RetopoTool::CaptureDefinitionWatch() {
    hasDefinitionWatch_ = false;
    definitionIdentityRev_ = 0u;
    if (definitionId_.empty())
        return;
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return;
    if (auto rev = scene.GetPrimRevision(nullptr, definitionId_.c_str()); rev) {
        definitionIdentityRev_ = rev.Value().identity;
        hasDefinitionWatch_ = true;
    }
}

void RetopoTool::HandleModalChoice(std::string_view optionId,
                                   std::string_view value,
                                   const ActionModalHost* modalHost) {
    struct ModalScope {
        const ActionModalHost* prev = g_activeModalHost;
        explicit ModalScope(const ActionModalHost* cur) { g_activeModalHost = cur; }
        ~ModalScope() { g_activeModalHost = prev; }
    } scope(modalHost);

    if (optionId == "definition_choice") {
        (void)ChooseDefinition(value, nullptr);
    } else if (optionId == "launch_mode") {
        (void)ChooseLaunchMode(value, nullptr, modalHost);
    }
}

void RetopoTool::Activate(const ToolHost& toolHost) {
    GetRetopoHost().activeTool = this;
    projector_.SetSceneEnabled(true, nullptr);
    ClearTransientState();
    definitionId_.clear();
    hasDefinitionWatch_ = false;
    definitionIdentityRev_ = 0u;
    definition_ = {};
    definitionMissing_ = false;
    awaitingDefinitionDecision_ = false;
    definitionRecoveryError_.clear();
    activeOutputMeshId_.clear();
    activeOutputMeshStamp_ = {};
    pendingLaunchMeshId_.clear();
    cancelingSession_ = false;
    settings_ = {};
    meshSettings_ = {};
    symmetry_ = {};
    strokeMode_ = StrokeMode::Path;
    fieldGuideMode_ = FieldGuideMode::FlowGuide;
    activeStrokeHardEdge_ = true;
    symmetry_.enabled = true;
    PullHostSymmetryIntoTool();
    symmetryReferenceId_.clear();
    symmetryRefIdentityRev_ = 0u;
    symmetryRefTransformRev_ = 0u;
    symmetryFrameBound_ = false;
    symmetryFrameValid_ = false;

    const Scene scene = GetRetopoHost().Scene();
    const Selection selection = GetRetopoHost().Selection();
    if (!scene.Available())
        return;

    if (selection) {
        auto chooseDefinition = [&](const std::string& id) {
            if (IsRetopoDefinitionPrimPath(scene, id))
                definitionId_ = id;
        };
        chooseDefinition(selection.ActiveObject());
        if (definitionId_.empty()) {
            for (const std::string& id : selection.SelectedObjects()) {
                chooseDefinition(id);
                if (!definitionId_.empty())
                    break;
            }
        }
    }

    if (!definitionId_.empty()) {
        if (!LoadDefinition(&toolHost))
            return;
    } else {
        CaptureActiveOutputMeshFromSelection();
        pendingLaunchMeshId_ = activeOutputMeshId_;
        activeOutputMeshId_.clear();
        activeOutputMeshStamp_ = {};
        BindSymmetryReference(pendingLaunchMeshId_);
        projector_.SetExcludedObjectId({});
        projector_.SetReferenceObjectIds(
            pendingLaunchMeshId_.empty()
                ? std::vector<std::string>{}
                : std::vector<std::string>{pendingLaunchMeshId_});
        settings_.sampleSpacing = projector_.DefaultWorldSpacing();
        SyncResolutionSettingsToMesh();
        if (!pendingLaunchMeshId_.empty()) {
            if (selection)
                (void)selection.SetMode(CLAY_SELECT_OBJECT);
            if (GetRetopoHost().uiApi && GetRetopoHost().uiApi->open_action_modal)
                (void)GetRetopoHost().uiApi->open_action_modal("retopo.launch", "{}");
            SetStatus(&toolHost, "Choose Edit Mesh or Create New to begin Retopo.");
            return;
        }
    }

    if (selection) {
        (void)selection.SetMode(CLAY_SELECT_OBJECT);
        (void)selection.SetSelectedObjects({}, CLAY_SEL_OP_REPLACE, nullptr);
        (void)selection.ClearHover();
    }
    SetStatus(&toolHost,
              "Retopo: edit guides; Apply saves the definition. Bake To Mesh creates or updates geometry.");
}

bool RetopoTool::ChooseLaunchMode(std::string_view mode,
                                  const ToolHost* toolHost,
                                  const ActionModalHost* modalHost) {
    if (pendingLaunchMeshId_.empty())
        return false;
    if (mode == "cancel") {
        CloseRetopoModal("retopo.launch");
        if (toolHost && toolHost->Valid()) {
            (void)toolHost->InvokeStandardToolAction("cancel");
        } else {
            CancelToolSession(ToolHost(nullptr));
            if (modalHost)
                (void)modalHost->ExecuteCommand("tool.activate", "{\"toolId\":\"select\"}");
            else if (GetRetopoHost().toolsApi && GetRetopoHost().toolsApi->activate_tool)
                (void)GetRetopoHost().toolsApi->activate_tool("select");
        }
        return true;
    }
    if (mode != "edit_mesh" && mode != "create_new")
        return false;

    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available() || !IsMeshPrimPath(scene, pendingLaunchMeshId_)) {
        SetStatus(toolHost, "The selected mesh no longer exists.", CLAY_SEVERITY_WARNING);
        return false;
    }

    definition_.editMesh = (mode == "edit_mesh");
    BindSymmetryReference(pendingLaunchMeshId_);
    if (definition_.editMesh) {
        activeOutputMeshId_ = pendingLaunchMeshId_;
        definition_.referenceMeshIds.clear();
        if (auto meshPaths = scene.ListPrimsOfType(nullptr, "mesh"); meshPaths) {
            for (const std::string& id : meshPaths.Value()) {
                if (id != activeOutputMeshId_ &&
                    scene.IsVisibleInHierarchy(nullptr, id.c_str()) &&
                    scene.IsPrimVisibleInIsolation(nullptr, id.c_str())) {
                    definition_.referenceMeshIds.push_back(id);
                }
            }
        }
        projector_.SetReferenceObjectIds(definition_.referenceMeshIds);
        projector_.SetExcludedObjectId(activeOutputMeshId_);
        RefreshActiveBoundaryConstraints();
    } else {
        definition_.referenceMeshIds = {pendingLaunchMeshId_};
        projector_.SetReferenceObjectIds(definition_.referenceMeshIds);
    }

    if (!PersistDefinition(toolHost))
        return false;
    pendingLaunchMeshId_.clear();
    CloseRetopoModal("retopo.launch");
    HideActiveOutputMeshForTool();
    if (const Selection selection = GetRetopoHost().Selection()) {
        (void)selection.SetSelectedObjects({}, CLAY_SEL_OP_REPLACE, nullptr);
        (void)selection.ClearHover();
    }
    MarkMeshPreviewDirty();
    renderer_.MarkDirty();
    return true;
}

void RetopoTool::ApplyToolSession(const ToolHost& toolHost) {
    if (gesture_ != Gesture::None) {
        SetStatus(&toolHost,
                  "Finish the Retopo gesture before applying or switching tools.",
                  CLAY_SEVERITY_WARNING);
        return;
    }
    if (IsAwaitingLaunchDecision())
        return;
    if (DefinitionChangedExternally() && !LoadDefinition(&toolHost) && !definitionMissing_)
        return;
    if (!definitionMissing_ && !definitionId_.empty()) {
        if (!PersistDefinition(&toolHost))
            return;
        if (const Selection selection = GetRetopoHost().Selection()) {
            const char* paths[1] = {definitionId_.c_str()};
            (void)selection.SetSelectedObjects(paths, CLAY_SEL_OP_REPLACE, definitionId_.c_str());
        }
    }
    DoneTool(&toolHost);
}

void RetopoTool::CancelToolSession(const ToolHost&) {
    cancelingSession_ = true;
    awaitingDefinitionDecision_ = false;
    pendingLaunchMeshId_.clear();
    CloseRetopoModal("retopo.launch");
    CloseRetopoModal("retopo.definition");
    ClearTubeGuideWarning();
    boundarySpan_.Cancel(guides_, hover_);
    ClearGesture();
    strokes_.Clear();
}

void RetopoTool::Deactivate(const ToolHost& toolHost) {
    CacheHotState();
    if (!cancelingSession_ &&
        gesture_ == Gesture::None &&
        !IsAwaitingLaunchDecision() &&
        !definitionMissing_ &&
        !definitionId_.empty()) {
        if (!DefinitionChangedExternally()) {
            if (PersistDefinition(&toolHost)) {
                if (const Selection selection = GetRetopoHost().Selection()) {
                    const char* paths[1] = {definitionId_.c_str()};
                    (void)selection.SetSelectedObjects(
                        paths, CLAY_SEL_OP_REPLACE, definitionId_.c_str());
                }
            }
        }
    }

    cancelingSession_ = false;
    definitionMissing_ = false;
    awaitingDefinitionDecision_ = false;
    definitionRecoveryError_.clear();
    pendingLaunchMeshId_.clear();
    CloseRetopoModal("retopo.launch");
    CloseRetopoModal("retopo.definition");
    hasDefinitionWatch_ = false;
    definitionIdentityRev_ = 0u;
    definitionId_.clear();
    symmetryReferenceId_.clear();
    symmetryRefIdentityRev_ = 0u;
    symmetryRefTransformRev_ = 0u;
    symmetryFrameBound_ = false;
    symmetryFrameValid_ = false;
    RestoreHiddenOutputMeshes();
    ClearTransientState();
    bakedMeshOverlay_.Clear();
    activeOutputMeshId_.clear();
    activeOutputMeshStamp_ = {};
    projector_.SetExcludedObjectId({});
    projector_.SetSceneEnabled(false, nullptr);
    auto& host = GetRetopoHost();
    if (host.activeTool == this)
        host.activeTool = nullptr;
}

void RetopoTool::OnSceneWillChange() {
    RestoreHiddenOutputMeshes();
    ClearTransientState();
    bakedMeshOverlay_.Clear();
    definitionId_.clear();
    hasDefinitionWatch_ = false;
    definitionIdentityRev_ = 0u;
    activeOutputMeshId_.clear();
    activeOutputMeshStamp_ = {};
    pendingLaunchMeshId_.clear();
    symmetryReferenceId_.clear();
    symmetryFrameBound_ = false;
    symmetryFrameValid_ = false;
    GetRetopoMeshCache().Clear();
}

RetopoTool::ViewportState RetopoTool::CurrentViewportState(
    const ClayViewportCamera* viewOverride) const {
    ViewportState state;
    const ClayViewportCamera* src = nullptr;
    if (viewOverride && HasViewportCamera(*viewOverride))
        src = viewOverride;
    else if (hasLastViewport_ && HasViewportCamera(lastViewport_))
        src = &lastViewport_;
    if (src) {
        state.view = *src;
        state.camera = CameraStateFromViewportCamera(*src);
        state.width = std::max(1, static_cast<int>(src->viewport_width));
        state.height = std::max(1, static_cast<int>(src->viewport_height));
        state.valid = true;
    }
    return state;
}

bool RetopoTool::OnPointerDown(const ClayToolPointerEvent& ev,
                               const ToolHost& toolHost) {
    if (IsAwaitingLaunchDecision() || ev.button != CLAY_MOUSE_LEFT)
        return false;
    if (!RequireDefinitionForEditing(&toolHost))
        return true;

    if (HasViewportCamera(ev.camera)) {
        lastViewport_ = ev.camera;
        hasLastViewport_ = true;
        projector_.SetViewport(&ev.camera);
    }

    const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
    const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
    const bool doubleClick = ev.double_click != CLAY_FALSE;
    const Vec2 screen(ev.screen_pos);
    const Vec2 local(ev.viewport_pos);

    if (symmetry_.enabled && gesture_ != Gesture::MarqueeGuides &&
        gesture_ != Gesture::AdjustDensity && gesture_ != Gesture::DragAnchor &&
        gesture_ != Gesture::NudgeSegment) {
        RefreshSymmetryGuideSurface(screen);
    }

    const ViewportState state = CurrentViewportState(&ev.camera);
    lastCursorLocal_ = local;
    lastCursorScreen_ = screen;

    if (gesture_ == Gesture::OffsetLoop) {
        UpdateOffsetLoop(screen, local, state);
        FinishOffsetLoop(&toolHost);
        return true;
    }

    if (BeginDensitySlider(ev))
        return true;
    pointerDownLocal_ = local;
    const bool background = !projector_.PickSurface(screen);
    const int anchorId = ctrl ? -1 : picker_.PickAnchor(
        guides_, projector_, local, state.camera, state.width, state.height,
        picker_.AnchorRadiusPixels(settings_.snapPixels), true);
    if (const Anchor* anchor = guides_.FindAnchor(anchorId)) {
        if (anchor->boundary && shift) {
            SetStatus(&toolHost, "Existing mesh boundaries are immutable attachment guides.");
            return true;
        }
        if (!anchor->boundary && shift && !IsFieldGuidedMode()) {
            pendingPickAnchor_ = anchorId;
            gesture_ = Gesture::PendingAnchor;
            return true;
        }
        if (!anchor->boundary) {
            const bool fieldMode = IsFieldGuidedMode();
            activeStrokeHardEdge_ = fieldMode ? ((fieldGuideMode_ == FieldGuideMode::HardEdge) != shift) : true;
            const bool allowSnap = !fieldMode || activeStrokeHardEdge_;
            strokes_.Begin(local);
            strokes_.AppendSample(screen, allowSnap, true, guides_, projector_, picker_,
                                  state.camera, state.width, state.height,
                                  (!fieldMode && symmetry_.enabled) ? &symmetry_ : nullptr);
            gesture_ = Gesture::DrawStroke;
            return true;
        }
    }

    const auto pick = picker_.PickSegment(
        guides_, projector_, local, state.camera, state.width, state.height,
        settings_.snapPixels, true);
    if (ctrl) {
        if (background && !pick) {
            if (shift) {
                activeStrokeHardEdge_ = IsFieldGuidedMode()
                    ? (fieldGuideMode_ == FieldGuideMode::HardEdge)
                    : true;
                sliceGesture_.Begin(screen, local);
                sliceFrontmostOnly_ = false;
                lastSlicePreviewLocal_ = local;
                slicePreviewLoops_.clear();
                gesture_ = Gesture::SliceThroughMesh;
            }
            return true;
        }
        if (const auto pole = PickMeshPole(local, state.camera, state.width, state.height);
            pole && pole->isPinnedTarget) {
            if (const PatchFace* face = FindActivePatchFace(pole->patchId)) {
                const Snapshot before = guides_.CaptureSnapshot();
                if (guides_.SetPatchPoleTargetByAnchorCycle(face->anchors, std::nullopt)) {
                    CommitGuideEdit(before, true, "Reset Retopo Pole Target", &toolHost);
                    SetStatus(&toolHost, "Retopo: reset pole target to automatic placement.");
                    return true;
                }
            }
        }
        return HandleCtrlClickAt(local, state.camera, state.width, state.height, toolHost);
    }

    if (pick) {
        const Segment* segment = guides_.FindSegment(pick->segmentId);
        if (segment && !segment->boundary) {
            if (doubleClick) {
                const int loopId = segment->loopId > 0 ? segment->loopId : (segment->closed ? segment->id : 0);
                if (loopId > 0) {
                    SelectWholeLoop(loopId, shift);
                    ClearGesture();
                    return true;
                }
            }
            pendingPickGuide_ = pick->segmentId;
            pendingPickAdditive_ = shift;
            pendingPickHit_ = pick;
            if (!shift) {
                const bool fieldMode = IsFieldGuidedMode();
                activeStrokeHardEdge_ = fieldMode ? (fieldGuideMode_ == FieldGuideMode::HardEdge) : true;
                const bool allowSnap = !fieldMode || activeStrokeHardEdge_;
                strokes_.Begin(local);
                strokes_.AppendSample(screen, allowSnap, true, guides_, projector_, picker_,
                                      state.camera, state.width, state.height,
                                      (!fieldMode && symmetry_.enabled) ? &symmetry_ : nullptr);
            }
            gesture_ = Gesture::PickGuide;
            return true;
        }
    }

    if (!pick && !background && !ctrl) {
        if (const auto pole = PickMeshPole(local, state.camera, state.width, state.height)) {
            if (BeginPoleDrag(*pole, local))
                return true;
        }
    }
    if (!pick && background && shift && !IsFieldGuidedMode()) {
        hover_.Clear();
        marqueeGesture_.Begin(screen, local);
        marqueeAdditive_ = true;
        marqueeViewportPickId_ = ev.camera.viewport_id;
        gesture_ = Gesture::MarqueeGuides;
        return true;
    }
    if (!pick && background) {
        hover_.Clear();
        activeStrokeHardEdge_ = IsFieldGuidedMode()
            ? ((fieldGuideMode_ == FieldGuideMode::HardEdge) != shift)
            : true;
        sliceGesture_.Begin(screen, local);
        sliceFrontmostOnly_ = true;
        lastSlicePreviewLocal_ = local;
        slicePreviewLoops_.clear();
        gesture_ = Gesture::SliceThroughMesh;
        return true;
    }

    if (IsFieldGuidedMode()) {
        activeStrokeHardEdge_ = (fieldGuideMode_ == FieldGuideMode::HardEdge) != shift;
        hover_.Clear();
        strokes_.Begin(local);
        gesture_ = Gesture::DrawStroke;
        if (activeStrokeHardEdge_) {
            picker_.UpdateHover(guides_, projector_, hover_, local,
                                state.camera, state.width, state.height,
                                settings_.snapPixels, false, false, true);
        }
        strokes_.AppendSample(screen, activeStrokeHardEdge_, true, guides_, projector_, picker_,
                              state.camera, state.width, state.height, nullptr);
        return true;
    }

    const bool drawSpine = (strokeMode_ == StrokeMode::Spine) != shift;
    if (drawSpine) {
        if (const std::optional<SurfacePoint> hit = projector_.PickSurface(screen)) {
            hover_.Clear();
            BeginSpineStroke(screen, local, *hit);
            return true;
        }
    }

    const int boundaryAnchorId = picker_.PickBoundaryVertexAnchor(
        guides_, projector_, local, state.camera, state.width, state.height, settings_.snapPixels);
    if (boundaryAnchorId >= 0) {
        const bool promotedBoundaryAnchor =
            guides_.AnchorParticipatesInPatchGraph(boundaryAnchorId);
        if (boundarySpan_.Begin(guides_, picker_, projector_, local,
                                state.camera, state.width, state.height,
                                settings_.snapPixels, hover_, promotedBoundaryAnchor)) {
            if (!promotedBoundaryAnchor) {
                gesture_ = Gesture::PromoteBoundarySpan;
                return true;
            }
            strokes_.Begin(local);
            strokes_.AppendSample(screen, true, true, guides_, projector_, picker_,
                                  state.camera, state.width, state.height,
                                  symmetry_.enabled ? &symmetry_ : nullptr);
            gesture_ = Gesture::DrawOrPromoteBoundarySpan;
            return true;
        }
    }

    hover_.Clear();
    strokes_.Begin(local);
    gesture_ = Gesture::DrawStroke;
    picker_.UpdateHover(guides_, projector_, hover_, local,
                        state.camera, state.width, state.height,
                        settings_.snapPixels, false, false, true);
    strokes_.AppendSample(screen, true, true, guides_, projector_, picker_,
                          state.camera, state.width, state.height,
                          symmetry_.enabled ? &symmetry_ : nullptr);
    return true;
}

bool RetopoTool::OnPointerMove(const ClayToolPointerEvent& ev,
                               const ToolHost& toolHost) {
    if (definitionMissing_)
        return false;
    if (HasViewportCamera(ev.camera)) {
        lastViewport_ = ev.camera;
        hasLastViewport_ = true;
        projector_.SetViewport(&ev.camera);
    }

    const bool shift = (ev.modifiers & CLAY_MOD_SHIFT) != 0u;
    const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
    const Vec2 screen(ev.screen_pos);
    const Vec2 local(ev.viewport_pos);

    if (symmetry_.enabled && gesture_ != Gesture::MarqueeGuides &&
        gesture_ != Gesture::AdjustDensity && gesture_ != Gesture::DragAnchor &&
        gesture_ != Gesture::NudgeSegment) {
        RefreshSymmetryGuideSurface(screen);
    }

    const ViewportState state = CurrentViewportState(&ev.camera);
    lastCursorLocal_ = local;
    lastCursorScreen_ = screen;

    if (gesture_ == Gesture::PickGuide) {
        if (Distance(local, pointerDownLocal_) <= kClickMovementPixels)
            return true;
        BeginPickedGuideDrag(state, toolHost);
        if (gesture_ == Gesture::None)
            return true;
    }
    if (gesture_ == Gesture::PendingAnchor &&
        Distance(local, pointerDownLocal_) > kClickMovementPixels) {
        BeginPickedAnchorDrag(toolHost);
        if (gesture_ == Gesture::None)
            return true;
    }

    switch (gesture_) {
    case Gesture::MarqueeGuides:
        marqueeGesture_.Update(screen, local, kClickMovementPixels);
        return true;
    case Gesture::AdjustDensity:
        UpdateDensitySlider(local);
        return true;
    case Gesture::PickGuide:
    case Gesture::PendingAnchor:
        return true;
    case Gesture::DrawOrPromoteBoundarySpan:
        strokes_.MarkMove(local);
        boundarySpan_.Update(guides_, picker_, projector_, local,
                             state.camera, state.width, state.height,
                             settings_.snapPixels, hover_);
        if (boundarySpan_.IsBoundaryRoleActive()) {
            strokes_.Clear();
            return true;
        }
        picker_.UpdateHover(guides_, projector_, hover_, local,
                            state.camera, state.width, state.height,
                            settings_.snapPixels, false, false, true);
        strokes_.AppendSample(screen, false, false, guides_, projector_, picker_,
                              state.camera, state.width, state.height,
                              symmetry_.enabled ? &symmetry_ : nullptr);
        return true;
    case Gesture::DrawStroke: {
        const bool fieldMode = IsFieldGuidedMode();
        const bool allowSnap = !fieldMode || activeStrokeHardEdge_;
        strokes_.MarkMove(local);
        if (allowSnap) {
            picker_.UpdateHover(guides_, projector_, hover_, local,
                                state.camera, state.width, state.height,
                                settings_.snapPixels, shift, false, true);
        } else {
            hover_.Clear();
        }
        strokes_.AppendSample(screen, false, false, guides_, projector_, picker_,
                              state.camera, state.width, state.height,
                              (!fieldMode && symmetry_.enabled) ? &symmetry_ : nullptr);
        return true;
    }
    case Gesture::DragAnchor: {
        const auto mesh = GetRetopoMeshCache().Acquire(edits_.AnchorDragSurfaceId(), nullptr, true, false);
        edits_.UpdateAnchorDrag(screen, guides_, projector_, picker_,
                                state.camera, state.width, state.height, hover_, mesh);
        ApplySymmetryConstraintsToGuides();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
        return true;
    }
    case Gesture::NudgeSegment: {
        const auto mesh = GetRetopoMeshCache().Acquire(edits_.SegmentNudgeSurfaceId(), nullptr, true, false);
        edits_.UpdateSegmentNudge(screen, guides_, projector_, mesh);
        ApplySymmetryConstraintsToGuides();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
        return true;
    }
    case Gesture::PromoteBoundarySpan:
        boundarySpan_.Update(guides_, picker_, projector_, local,
                             state.camera, state.width, state.height,
                             settings_.snapPixels, hover_);
        return true;
    case Gesture::SliceThroughMesh:
        sliceGesture_.Update(screen, local, kRetopoSliceMinDragPixels);
        UpdateSlicePreview(screen, local, state);
        return true;
    case Gesture::DragPole:
        UpdatePoleDrag(screen, local);
        return true;
    case Gesture::OffsetLoop:
        UpdateOffsetLoop(screen, local, state);
        return true;
    case Gesture::SlideLoop:
        UpdateLoopSlide(screen);
        return true;
    case Gesture::DrawSpine:
        UpdateSpineStroke(screen, local);
        return true;
    case Gesture::None:
        UpdateIdleHover(local, state.camera, state.width, state.height, shift, ctrl);
        return false;
    }
    return false;
}

bool RetopoTool::OnPointerUp(const ClayToolPointerEvent& ev,
                             const ToolHost& toolHost) {
    if (HasViewportCamera(ev.camera)) {
        lastViewport_ = ev.camera;
        hasLastViewport_ = true;
        projector_.SetViewport(&ev.camera);
    }
    if (ev.button != CLAY_MOUSE_LEFT)
        return false;

    const ViewportState state = CurrentViewportState(&ev.camera);
    const Vec2 screen(ev.screen_pos);
    const Vec2 local(ev.viewport_pos);

    if (gesture_ == Gesture::PickGuide &&
        Distance(local, pointerDownLocal_) > kClickMovementPixels) {
        BeginPickedGuideDrag(state, toolHost);
        if (gesture_ == Gesture::None)
            return true;
    }
    if (gesture_ == Gesture::PendingAnchor &&
        Distance(local, pointerDownLocal_) > kClickMovementPixels) {
        BeginPickedAnchorDrag(toolHost);
        if (gesture_ == Gesture::None)
            return true;
    }

    switch (gesture_) {
    case Gesture::MarqueeGuides:
        FinishGuideMarquee(screen, local, state);
        ClearGesture();
        return true;
    case Gesture::AdjustDensity:
        FinishDensitySlider(local, toolHost);
        return true;
    case Gesture::PickGuide:
        SelectGuide(pendingPickGuide_, pendingPickAdditive_);
        strokes_.Clear();
        ClearGesture();
        return true;
    case Gesture::PendingAnchor:
        ClearGesture();
        return true;
    case Gesture::DrawOrPromoteBoundarySpan:
        boundarySpan_.Update(guides_, picker_, projector_, local,
                             state.camera, state.width, state.height,
                             settings_.snapPixels, hover_);
        if (boundarySpan_.IsBoundaryRoleActive()) {
            strokes_.Clear();
            if (std::optional<RetopoEditCommit> commit = boundarySpan_.Finish(
                    guides_, picker_, projector_, local,
                    state.camera, state.width, state.height, settings_.snapPixels)) {
                CommitGuideEdit(*commit, &toolHost);
                ClearGesture();
                return true;
            }
            boundarySpan_.Cancel(guides_, hover_);
            ClearGesture();
            return true;
        }
        return FinishDrawStroke(screen, local, state.camera, state.width, state.height, toolHost);
    case Gesture::DrawStroke:
        if (Distance(local, pointerDownLocal_) <= kClickMovementPixels && !strokes_.HasMoved()) {
            selectedGuideIds_.clear();
            renderer_.MarkDirty();
            strokes_.Clear();
            ClearGesture();
            return true;
        }
        return FinishDrawStroke(screen, local, state.camera, state.width, state.height, toolHost);
    case Gesture::DragAnchor: {
        const auto mesh = GetRetopoMeshCache().Acquire(edits_.AnchorDragSurfaceId(), nullptr, true, false);
        edits_.UpdateAnchorDrag(screen, guides_, projector_, picker_,
                                state.camera, state.width, state.height, hover_, mesh);
        ApplySymmetryConstraintsToGuides();
        CommitGuideEdit(edits_.FinishAnchorDrag(guides_), &toolHost);
        ClearGesture();
        return true;
    }
    case Gesture::NudgeSegment: {
        const auto mesh = GetRetopoMeshCache().Acquire(edits_.SegmentNudgeSurfaceId(), nullptr, true, false);
        edits_.UpdateSegmentNudge(screen, guides_, projector_, mesh);
        ApplySymmetryConstraintsToGuides();
        CommitGuideEdit(edits_.FinishSegmentNudge(guides_), &toolHost);
        ClearGesture();
        return true;
    }
    case Gesture::PromoteBoundarySpan:
        if (std::optional<RetopoEditCommit> commit = boundarySpan_.Finish(
                guides_, picker_, projector_, local,
                state.camera, state.width, state.height, settings_.snapPixels)) {
            CommitGuideEdit(*commit, &toolHost);
        }
        ClearGesture();
        return true;
    case Gesture::SliceThroughMesh:
        if (!sliceGesture_.moved) {
            selectedGuideIds_.clear();
            renderer_.MarkDirty();
        }
        return FinishSliceThroughMesh(screen, local, state, toolHost);
    case Gesture::DragPole:
        FinishPoleDrag(screen, local, toolHost);
        return true;
    case Gesture::OffsetLoop:
        return true;
    case Gesture::SlideLoop:
        FinishLoopSlide(toolHost);
        return true;
    case Gesture::DrawSpine:
        return FinishSpineStroke(screen, local, toolHost);
    case Gesture::None:
        return false;
    }
    return false;
}

void RetopoTool::CancelSelectionGesture(const ToolHost&) {
    strokes_.Clear();
    boundarySpan_.Cancel(guides_, hover_);
    ClearGesture();
}

bool RetopoTool::OnKeyDown(ClayKeyCode keyCode,
                           uint32_t /*modifiers*/,
                           const ClayViewportCamera& view,
                           const ToolHost& toolHost) {
    if (HasViewportCamera(view)) {
        lastViewport_ = view;
        hasLastViewport_ = true;
        projector_.SetViewport(&view);
    }
    if ((keyCode == CLAY_KEY_BACKSPACE || keyCode == CLAY_KEY_DELETE) && !RequireDefinitionForEditing(&toolHost))
        return true;
    if (keyCode == CLAY_KEY_ESCAPE) {
        if (gesture_ == Gesture::MarqueeGuides || gesture_ == Gesture::PickGuide) {
            strokes_.Clear();
            ClearGesture();
            return true;
        }
        if (gesture_ == Gesture::PendingAnchor || gesture_ == Gesture::DragAnchor ||
            gesture_ == Gesture::NudgeSegment || gesture_ == Gesture::AdjustDensity) {
            ClearGesture();
            return true;
        }
        if (gesture_ == Gesture::DrawStroke || gesture_ == Gesture::DrawOrPromoteBoundarySpan) {
            strokes_.Clear();
            boundarySpan_.Cancel(guides_, hover_);
            ClearGesture();
            return true;
        }
        if (gesture_ == Gesture::SliceThroughMesh || gesture_ == Gesture::DragPole ||
            gesture_ == Gesture::OffsetLoop || gesture_ == Gesture::SlideLoop ||
            gesture_ == Gesture::DrawSpine) {
            ClearGesture();
            return true;
        }
        if (gesture_ == Gesture::PromoteBoundarySpan) {
            boundarySpan_.Cancel(guides_, hover_);
            ClearGesture();
            return true;
        }
        return false;
    }

    if ((keyCode == CLAY_KEY_ENTER || keyCode == CLAY_KEY_KP_ENTER) && gesture_ == Gesture::OffsetLoop) {
        FinishOffsetLoop(&toolHost);
        return true;
    }

    if (gesture_ == Gesture::None && keyCode == CLAY_KEY_L) {
        const int loopId = ResolveTargetLoopId();
        if (loopId > 0) {
            SelectWholeLoop(loopId, false);
            return true;
        }
    }

    if (gesture_ == Gesture::None && keyCode == CLAY_KEY_O) {
        if (!RequireDefinitionForEditing(&toolHost))
            return true;
        const int loopId = ResolveTargetLoopId();
        if (loopId > 0) {
            BeginOffsetLoop(loopId, lastCursorLocal_, &toolHost);
            return true;
        }
        SetStatus(&toolHost,
                  "Retopo: hover or select a loop before pressing O to offset it.",
                  CLAY_SEVERITY_INFO);
        return true;
    }

    if (gesture_ == Gesture::None && keyCode == CLAY_KEY_K) {
        if (!RequireDefinitionForEditing(&toolHost))
            return true;
        const int loopId = ResolveTargetLoopId();
        if (loopId > 0) {
            const Snapshot before = guides_.CaptureSnapshot();
            if (guides_.ToggleLoopCap(loopId)) {
                CommitGuideEdit(before, true, "Toggle Retopo Loop Cap", &toolHost);
                SetStatus(&toolHost,
                          guides_.IsLoopCapped(loopId)
                              ? "Retopo: quad cap enabled for terminal loop."
                              : "Retopo: loop interior returned to open hole.");
            }
            return true;
        }
    }

    if (gesture_ == Gesture::None && keyCode == CLAY_KEY_C && hover_.anchorId >= 0) {
        if (!RequireDefinitionForEditing(&toolHost))
            return true;
        const Snapshot before = guides_.CaptureSnapshot();
        const int nextState = guides_.ToggleAnchorCornerState(hover_.anchorId);
        if (nextState >= -1) {
            CommitGuideEdit(before,
                            !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                            "Toggle Retopo Junction Corner",
                            &toolHost);
            SetStatus(&toolHost,
                      nextState == 0 ? "Retopo junction: Smooth (straight flow)."
                      : nextState == 1 ? "Retopo junction: Corner (hard turn)."
                                       : "Retopo junction: Auto corner classification.");
            return true;
        }
    }

    if (gesture_ == Gesture::None && keyCode == CLAY_KEY_TAB) {
        if (!RequireDefinitionForEditing(&toolHost))
            return true;
        const ViewportState state = CurrentViewportState(&view);
        const int liveFaceId = PickLivePatchFace(lastCursorLocal_, state.camera, state.width, state.height);
        if (liveFaceId >= 0) {
            if (const PatchFace* face = FindActivePatchFace(liveFaceId)) {
                const Snapshot before = guides_.CaptureSnapshot();
                if (guides_.CyclePatchPatternByAnchorCycle(face->anchors, 1)) {
                    CommitGuideEdit(before, true, "Cycle Retopo Patch Pattern", &toolHost);
                    SetStatus(&toolHost, "Retopo: cycled quad pattern orientation.");
                    return true;
                }
            }
        }
    }

    if (keyCode == CLAY_KEY_BACKSPACE || keyCode == CLAY_KEY_DELETE) {
        if (!selectedGuideIds_.empty() && gesture_ == Gesture::None) {
            const Snapshot before = guides_.CaptureSnapshot();
            guides_.BeginTopologyRebuildBatch();
            for (int id : selectedGuideIds_)
                guides_.DeleteSegmentById(id);
            guides_.EndTopologyRebuildBatch();
            selectedGuideIds_.clear();
            CommitGuideEdit(before,
                            !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                            "Delete Selected Retopo Guides",
                            &toolHost);
            return true;
        }
        if (guides_.HasUserCurves()) {
            const Snapshot before = guides_.CaptureSnapshot();
            guides_.PopLastSegment();
            CommitGuideEdit(before, true, "Delete Retopo Segment", &toolHost);
            return true;
        }
        return false;
    }

    return false;
}

void RetopoTool::Update(const ToolHost& toolHost) {
    if (IsAwaitingLaunchDecision())
        return;
    if (DefinitionChangedExternally() && !persistingDefinition_) {
        ClearGesture();
        if (!LoadDefinition(&toolHost)) {
            meshPreview_.Clear();
            meshingSnapshotValid_ = false;
            return;
        }
    }
    if (definitionMissing_)
        return;
    // Detect external vertex/topology edits on the edit target mesh so boundary guides stay synced.
    if (definition_.editMesh && !activeOutputMeshId_.empty() && gesture_ == Gesture::None) {
        const RetopoMeshStamp curStamp = RetopoMeshCache::QueryStamp(activeOutputMeshId_);
        if (curStamp != activeOutputMeshStamp_) {
            activeOutputMeshStamp_ = curStamp;
            UpdateActiveBoundaryConstraints();
        }
    }
    RefreshSymmetryFrame();
    PruneGuideSelection();
    EnsureMeshPreview();
    if (gesture_ == Gesture::None && densityBaselineCounts_.empty())
        RefreshDensityBaseline();
}

void RetopoTool::OnHistoryChanged(const ToolHost& toolHost) {
    if (persistingDefinition_) {
        if (!committingDivisions_)
            MarkMeshPreviewDirty();
        bakedMeshOverlay_.MarkDirty();
        renderer_.MarkDirty();
        return;
    }
    densityBaselineCounts_.clear();
    densityFactor_ = 1.0f;
    ClearTubeGuideWarning();
    if (!symmetryReferenceId_.empty())
        BindSymmetryReference(symmetryReferenceId_);
    if (DefinitionChangedExternally()) {
        ClearGesture();
        if (!LoadDefinition(&toolHost)) {
            meshPreview_.Clear();
            meshingSnapshotValid_ = false;
            return;
        }
    } else if (!activeOutputMeshId_.empty() && !ActiveOutputMesh(false)) {
        LoadDefinition(&toolHost);
    } else if (!definitionMissing_) {
        UpdateActiveBoundaryConstraints();
    }
    if (definitionMissing_)
        return;
    MarkMeshPreviewDirty();
    bakedMeshOverlay_.MarkDirty();
    renderer_.MarkDirty();
}

void RetopoTool::BuildViewportOverlay(const ClayViewportCamera& view,
                                      const OverlayDrawer& drawer,
                                      const ToolHost&) {
    if (!HasViewportCamera(view))
        return;

    lastViewport_ = view;
    hasLastViewport_ = true;

    const CameraState camera = CameraStateFromViewportCamera(view);
    const int viewportWidth = std::max(1, static_cast<int>(view.viewport_width));
    const int viewportHeight = std::max(1, static_cast<int>(view.viewport_height));
    const float depthBias = DepthBias();

    bakedMeshOverlay_.BuildViewportOverlay(drawer,
                                           view,
                                           kRetopoBakedChannel,
                                           ActiveOutputMesh(false),
                                           "retopo",
                                           depthBias,
                                           definitionId_);

    meshPreview_.BuildViewportOverlay(drawer, view, kRetopoPreviewChannel, "retopo");

    std::optional<ColorRGBA8> activeStrokeColor;
    if (IsFieldGuidedMode() && gesture_ == Gesture::DrawStroke) {
        activeStrokeColor = activeStrokeHardEdge_ ? kHardEdgeColor : kFlowGuideColor;
    }
    renderer_.BuildGuides(drawer,
                          view,
                          guides_,
                          strokes_,
                          projector_,
                          hover_,
                          edits_.ActiveSegmentId(),
                          boundarySpan_.PreviewPoints(),
                          meshSettings_,
                          camera,
                          viewportWidth,
                          viewportHeight,
                          depthBias,
                          selectedGuideIds_,
                          &meshPreview_.Result().guideDivisions,
                          activeStrokeColor);

    const MeshingGuideView activePatchView = ActiveMeshingGuideView();
    std::vector<StrokeMergeIndicator> mergeIndicators;
    if (gesture_ == Gesture::DrawStroke && strokes_.Samples().size() >= 2u) {
        mergeIndicators = strokes_.ComputeMergeIndicators(
            guides_, projector_, picker_, camera, viewportWidth, viewportHeight);
    }
    const std::vector<RetopoMeshPole> interactablePoles = InteractableMeshPoles();
    renderer_.BuildOverlay(drawer,
                           guides_,
                           strokes_,
                           hover_,
                           edits_.ActiveAnchorId(),
                           boundarySpan_.CandidatePoints(),
                           activePatchView,
                           SymmetryLinePreselectPoint(camera, viewportWidth, viewportHeight),
                           camera,
                           viewportWidth,
                           viewportHeight,
                           depthBias,
                           mergeIndicators,
                           interactablePoles,
                           gesture_ == Gesture::DragPole ? poleDragPatchId_ : -1);

    BuildSliceGestureOverlay(drawer, depthBias);
    BuildSpineStrokeOverlay(drawer, depthBias);
    BuildOffsetLoopOverlay(drawer, depthBias);
    BuildGuideMarqueeOverlay(view, drawer);
    BuildDensitySliderOverlay(view, drawer);

    if (!IsFieldGuidedMode()) {
        BuildSymmetrySurfaceGuide(drawer, depthBias);
    }
}

void RetopoTool::BuildPropertyEditorOptions(std::vector<ToolOptionValue>& options) const {
    const RetopoSettings defaultSettings;
    const RetopoMeshSettings defaultMeshSettings;

    options.clear();
    options.push_back(MakeEnumOption(
        "solver_mode",
        "Solver",
        IsFieldGuidedMode() ? "Field Guided" : "Manual Patch",
        {"Field Guided", "Manual Patch"},
        true,
        "Field Guided automatically retopologizes the full surface with adaptive density, soft Flow Guides, and exact Hard Edges. Manual Patch builds quads strictly from authored patch loops and spines."));

    if (IsFieldGuidedMode()) {
        options.push_back(MakeEnumOption(
            "field_guide_mode",
            "Guide Mode",
            fieldGuideMode_ == FieldGuideMode::HardEdge ? "Hard Edge" : "Flow Guide",
            {"Flow Guide", "Hard Edge"},
            true,
            "Flow Guide (amber) softly steers edge flow without creating holes. Hard Edge (emerald) constrains exact mesh edges. Hold Shift (on bare mesh or when slicing from empty space) to swap modes; Ctrl+click any guide to delete."));

        options.push_back(MakeToggleOption(
            "auto_spacing",
            "Automatic",
            settings_.autoSpacing,
            "Derive base quad edge size automatically from the reference mesh scale. Turn off to set custom base edge spacing."));
        if (settings_.autoSpacing) {
            char spacing[96];
            std::snprintf(spacing, sizeof(spacing),
                          "Automatic base spacing: %.4g world units.",
                          static_cast<double>(settings_.sampleSpacing));
            options.push_back(MakeLabelOption("auto_spacing_status", spacing));
        } else {
            options.push_back(MakeFloatOption(
                "spacing",
                "Base Edge Size",
                settings_.sampleSpacing,
                defaultSettings.sampleSpacing,
                0.002f,
                "Target world-space quad edge size on moderately curved regions."));
        }

        options.push_back(MakeFloatOption(
            "adaptive_density",
            "Adaptive Density",
            settings_.adaptiveDensity,
            defaultSettings.adaptiveDensity,
            0.05f,
            "0 = uniform quad size everywhere; 1 = strong curvature and tubular-thickness adaptation (denser on fingers/details, coarser on wide surfaces)."));
        options.push_back(MakeFloatOption(
            "guide_strength",
            "Guide Strength",
            settings_.guideStrength,
            defaultSettings.guideStrength,
            0.05f,
            "How strongly soft Flow Guides pull the surrounding cross-field orientation."));
    } else {
        options.push_back(MakeEnumOption(
            "stroke_mode",
            "Stroke Mode",
            strokeMode_ == StrokeMode::Spine ? "Spine" : "Path",
            {"Path", "Spine"},
            true,
            "Path draws freehand guide curves. Spine draws one line along a finger or limb to emit orthogonal rings on release. Hold Shift on the mesh to temporarily switch modes."));

        options.push_back(MakeEnumOption(
            "resolution_mode",
            "Resolution",
            settings_.resolutionMode == RetopoResolutionMode::AdaptiveError
                ? "Adaptive Error"
                : "Uniform",
            {"Uniform", "Adaptive Error"},
            true,
            "Uniform uses a constant target edge spacing. Adaptive Error allocates higher density automatically in curved areas (knuckles, fingertips, eyelids) based on surface deviation."));

        options.push_back(MakeToggleOption(
            "auto_spacing",
            "Automatic",
            settings_.autoSpacing,
            settings_.resolutionMode == RetopoResolutionMode::AdaptiveError
                ? "Derive surface error tolerance automatically from the reference mesh scale. Turn off to set custom tolerance and clamps."
                : "About 24 quad edges across the longest reference mesh dimension. Turn off to set an edge spacing."));
        if (settings_.resolutionMode == RetopoResolutionMode::AdaptiveError) {
            if (settings_.autoSpacing) {
                char toleranceText[112];
                std::snprintf(toleranceText, sizeof(toleranceText),
                              "Automatic surface tolerance: %.4g world units.",
                              static_cast<double>(settings_.surfaceError));
                options.push_back(MakeLabelOption("auto_spacing_status", toleranceText));
            } else {
                options.push_back(MakeFloatOption(
                    "surface_error",
                    "Surface Tolerance",
                    settings_.surfaceError,
                    defaultSettings.surfaceError,
                    0.0005f,
                    "Maximum chordal deviation from the reference surface. Smaller values add rings and edges in high-curvature areas."));
                options.push_back(MakeFloatOption(
                    "min_edge_length",
                    "Min Edge Length",
                    settings_.minEdgeLength,
                    defaultSettings.minEdgeLength,
                    0.001f,
                    "Optional minimum edge length clamp (0 = automatic). Prevents over-subdivision on micro-creases."));
                options.push_back(MakeFloatOption(
                    "max_edge_length",
                    "Max Edge Length",
                    settings_.maxEdgeLength,
                    defaultSettings.maxEdgeLength,
                    0.005f,
                    "Optional maximum edge length clamp (0 = automatic). Bounds edge stretch on flat areas."));
            }
        } else if (settings_.autoSpacing) {
            char spacing[96];
            std::snprintf(spacing, sizeof(spacing),
                          "Automatic edge spacing: %.4g world units.",
                          static_cast<double>(settings_.sampleSpacing));
            options.push_back(MakeLabelOption("auto_spacing_status", spacing));
        } else {
            options.push_back(MakeFloatOption(
                "spacing",
                "Edge Spacing",
                settings_.sampleSpacing,
                defaultSettings.sampleSpacing,
                0.002f,
                "Target world-space quad edge length and guide sample spacing. Smaller values produce denser mesh."));
        }

        options.push_back(MakeLabelOption("symmetry_header", "Symmetry"));
        options.push_back(MakeToggleOption(
            "symmetry_enabled",
            "Enabled",
            symmetry_.enabled,
            "Clamp guides to one side of the reference mesh's local plane and mirror baked geometry."));

        if (symmetry_.enabled) {
            options.push_back(MakeEnumOption(
                "symmetry_axis",
                "Axis",
                RetopoSymmetryAxisToken(symmetry_.axis),
                RetopoSymmetryAxisOptions(),
                true,
                "Reference mesh's local axis whose zero plane acts as the mirror line."));

            options.push_back(MakeEnumOption(
                "symmetry_direction",
                "Editable Side",
                symmetry_.direction == RetopoSymmetryDirection::PositiveToNegative
                    ? "Positive (+)"
                    : "Negative (-)",
                {"Positive (+)", "Negative (-)"},
                false,
                "Draw on this side of the reference mesh's local axis. Baked geometry is mirrored to the opposite side."));
        }
    }

    options.push_back(MakeLabelOption(
        "definition",
        "Definition",
        definitionId_.empty() ? "Created on first guide edit" : definitionId_));

    options.push_back(MakeFloatOption(
        "snap",
        "Snap Radius (px)",
        settings_.snapPixels,
        defaultSettings.snapPixels,
        1.0f,
        "Screen-space snap radius. Anchors use at least 32 pixels and take priority over incident curves."));
    options.push_back(MakeFloatOption(
        "depth_bias_multiplier",
        "Depth Bias",
        settings_.depthBiasMultiplier,
        defaultSettings.depthBiasMultiplier,
        0.05f,
        "Multiplier for Retopo clip-space render bias. Higher values reduce z-fighting but can draw through nearby surfaces."));
    options.push_back(MakeIntDragOption(
        "mesh_relax_passes",
        "Relaxation Passes",
        meshSettings_.relaxIterations,
        0,
        100,
        defaultMeshSettings.relaxIterations,
        1.0f,
        "Boundary-preserving quality passes for generated patch interiors."));
    if (meshSettings_.relaxIterations > 0) {
        options.push_back(MakeFloatOption(
            "mesh_relax_strength",
            "Relaxation Strength",
            meshSettings_.relaxStrength,
            defaultMeshSettings.relaxStrength,
            0.025f,
            "Weight of physical edge-length quality during patch interior fitting."));
    }

    if (!meshPreview_.Status().empty()) {
        options.push_back(MakeLabelOption("mesh_status", meshPreview_.Status()));
    }

    if (!selectedGuideIds_.empty()) {
        int minimum = std::numeric_limits<int>::max();
        int maximum = 0;
        int customCount = 0;
        for (int id : selectedGuideIds_) {
            if (const Segment* segment = guides_.FindSegment(id)) {
                const int count = ResolvedGuideDivisions(*segment);
                minimum = std::min(minimum, count);
                maximum = std::max(maximum, count);
                customCount += segment->divisions > 0 ? 1 : 0;
            }
        }
        const size_t count = selectedGuideIds_.size();
        options.push_back(MakeLabelOption("guide_selection", "Curves", std::to_string(count)));
        std::string edges = std::to_string(minimum);
        if (maximum != minimum)
            edges += " - " + std::to_string(maximum);
        options.push_back(MakeLabelOption("guide_edges_per_curve", "Edges / Curve", std::move(edges)));
        options.push_back(MakeLabelOption(
            "guide_density",
            "Density",
            customCount == 0
                ? "Auto"
                : (static_cast<size_t>(customCount) == count ? "Custom" : "Mixed")));
        options.push_back(MakeLabelOption(
            "guide_selection_hint",
            "Use the viewport Density slider to scale each curve's starting density."));
        options.push_back(MakeButtonOption(
            "reset_guide_divisions",
            "Reset Density Overrides",
            customCount > 0 && gesture_ == Gesture::None,
            std::to_string(customCount) + " Custom, " +
                std::to_string(count - static_cast<size_t>(customCount)) +
                " Auto. Reset custom edge counts to automatic density."));
        if (const int activeLoopId = ActiveSelectedLoopId(); activeLoopId > 0) {
            options.push_back(MakeButtonOption(
                "offset_selected_loop",
                "Offset Loop (O)",
                gesture_ == Gesture::None,
                "Drag outward or inward along the surface to create a concentric loop strip."));
            const bool capped = guides_.IsLoopCapped(activeLoopId);
            options.push_back(MakeButtonOption(
                "toggle_loop_cap",
                capped ? "Open Loop Hole (K)" : "Quad-Cap Loop (K)",
                gesture_ == Gesture::None,
                "Toggle whether this terminal loop generates an explicit quad cap or remains an open hole."));
        }
    }

    if (!IsFieldGuidedMode() && hasTubeGuideBands_) {
        options.push_back(MakeButtonOption(
            "generate_tube_guides",
            "Generate Tube Guides",
            gesture_ == Gesture::None && !IsAwaitingLaunchDecision(),
            "Add editable guides between connected loops."));
    }
    if (!tubeGuideGenerationError_.empty()) {
        options.push_back(MakeLabelOption("tube_guides_warning", tubeGuideGenerationError_));
    }
    options.push_back(MakeButtonOption(
        "clear",
        "Clear Guides",
        gesture_ == Gesture::None && guides_.HasUserCurves()));
    options.push_back(MakeButtonOption(
        "bake_mesh",
        "Bake Mesh",
        gesture_ == Gesture::None && !IsAwaitingLaunchDecision() &&
            meshPreview_.HasMesh() && meshPreview_.Result().unsupportedRegionCount == 0));
    options.push_back(MakeButtonOption(
        "cancel",
        "Cancel",
        true,
        "Discard definition edits from this session. Baked mesh changes remain separately undoable."));
    options.push_back(MakeButtonOption(
        "apply",
        "Save & Exit",
        gesture_ == Gesture::None && !IsAwaitingLaunchDecision(),
        "Save the Retopo Definition and exit without baking a mesh."));
}

bool RetopoTool::DrawPropertyEditorUI(const UiBuilder& ui,
                                      const ToolHost& toolHost) {
    if (!ui.Valid())
        return false;

    std::vector<ToolOptionValue> options;
    BuildPropertyEditorOptions(options);

    const auto find = [&](std::string_view id) -> const ToolOptionValue* {
        for (const auto& option : options) {
            if (option.id == id)
                return &option;
        }
        return nullptr;
    };

    const auto dispatchChange = [&](const ToolOptionValue& opt,
                                    bool boolVal,
                                    float floatVal,
                                    int32_t intVal,
                                    const std::string& strVal) {
        ClayToolOptionDesc desc{};
        desc.struct_size = sizeof(ClayToolOptionDesc);
        desc.id = opt.id.c_str();
        desc.label = opt.label.c_str();
        desc.kind = static_cast<uint32_t>(opt.kind);
        desc.bool_value = boolVal ? CLAY_TRUE : CLAY_FALSE;
        desc.float_value = floatVal;
        desc.int_value = intVal;
        desc.min_value = opt.minValue;
        desc.max_value = opt.maxValue;
        desc.string_value = strVal.c_str();
        desc.tooltip = opt.tooltip.c_str();
        desc.enabled = opt.enabled ? CLAY_TRUE : CLAY_FALSE;
        desc.default_value = opt.defaultValue;
        desc.drag_speed = opt.dragSpeed;
        desc.option_flags = opt.optionFlags;
        OnOptionChanged(opt.id, desc, toolHost);
    };

    const auto subsection = [&](const char* title) {
        ui.Spacing();
        ui.TextColored(kThemeUiAccent, title);
        ui.Separator();
    };

    const auto row = [&](std::string_view id) {
        const ToolOptionValue* opt = find(id);
        if (!opt)
            return;
        ui.PushId(opt->id.c_str());
        const bool disabled = !opt->enabled;
        if (disabled)
            ui.BeginDisabled(true);

        switch (opt->kind) {
        case CLAY_TOOL_OPT_TOGGLE: {
            bool v = opt->boolValue;
            if (ui.Checkbox(opt->label.c_str(), v))
                dispatchChange(*opt, v, opt->floatValue, opt->intValue, opt->stringValue);
            if (!opt->tooltip.empty())
                ui.Tooltip(opt->tooltip.c_str());
            break;
        }
        case CLAY_TOOL_OPT_FLOAT: {
            float v = opt->floatValue;
            const float speed = opt->dragSpeed > 0.0f ? opt->dragSpeed : 0.01f;
            const float minV = (opt->optionFlags & CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN) ? 0.0f : opt->minValue;
            const float maxV = (opt->optionFlags & CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX) ? 0.0f : opt->maxValue;
            if (ui.DragFloat(opt->label.c_str(), v, speed, minV, maxV))
                dispatchChange(*opt, opt->boolValue, v, opt->intValue, opt->stringValue);
            if (!opt->tooltip.empty())
                ui.Tooltip(opt->tooltip.c_str());
            break;
        }
        case CLAY_TOOL_OPT_INT: {
            int32_t v = opt->intValue;
            if (ui.InputInt(opt->label.c_str(), v)) {
                const int32_t clamped = std::clamp(
                    v,
                    static_cast<int32_t>(opt->minValue),
                    static_cast<int32_t>(opt->maxValue));
                dispatchChange(*opt, opt->boolValue, opt->floatValue, clamped, opt->stringValue);
            }
            if (!opt->tooltip.empty())
                ui.Tooltip(opt->tooltip.c_str());
            break;
        }
        case CLAY_TOOL_OPT_ENUM: {
            const bool segmented = (opt->optionFlags & CLAY_TOOL_OPT_FLAG_SEGMENTED) != 0u;
            if (segmented && !opt->enumOptions.empty()) {
                ui.Text(opt->label.c_str());
                for (size_t i = 0; i < opt->enumOptions.size(); ++i) {
                    if (i > 0u)
                        ui.SameLine();
                    const std::string& choice = opt->enumOptions[i];
                    if (ui.RadioButton(choice.c_str(), choice == opt->stringValue))
                        dispatchChange(*opt, opt->boolValue, opt->floatValue, opt->intValue, choice);
                }
            } else if (!opt->enumOptions.empty()) {
                std::vector<const char*> ptrs;
                ptrs.reserve(opt->enumOptions.size());
                int32_t idx = 0;
                for (size_t i = 0; i < opt->enumOptions.size(); ++i) {
                    ptrs.push_back(opt->enumOptions[i].c_str());
                    if (opt->enumOptions[i] == opt->stringValue)
                        idx = static_cast<int32_t>(i);
                }
                if (ui.Combo(opt->label.c_str(), idx, ptrs) &&
                    idx >= 0 && static_cast<size_t>(idx) < opt->enumOptions.size()) {
                    dispatchChange(*opt, opt->boolValue, opt->floatValue, opt->intValue,
                                   opt->enumOptions[static_cast<size_t>(idx)]);
                }
            }
            if (!opt->tooltip.empty())
                ui.Tooltip(opt->tooltip.c_str());
            break;
        }
        case CLAY_TOOL_OPT_LABEL: {
            ui.Text(opt->label.c_str());
            if (!opt->stringValue.empty()) {
                ui.SameLine();
                ui.TextColored(kThemeTextDim, opt->stringValue.c_str());
            }
            break;
        }
        case CLAY_TOOL_OPT_BUTTON: {
            if (ui.Button(opt->label.c_str(), -1.0f, 0.0f))
                dispatchChange(*opt, opt->boolValue, opt->floatValue, opt->intValue, opt->stringValue);
            if (!opt->tooltip.empty())
                ui.Tooltip(opt->tooltip.c_str());
            break;
        }
        default:
            break;
        }

        if (disabled)
            ui.EndDisabled();
        ui.PopId();
    };

    const auto buttonRow = [&](const char* rowLabel, std::string_view id) {
        const ToolOptionValue* opt = find(id);
        if (!opt)
            return;
        ui.PushId(opt->id.c_str());
        ui.Text(rowLabel);
        ui.SameLine();
        const bool disabled = !opt->enabled;
        if (disabled)
            ui.BeginDisabled(true);
        if (ui.Button(opt->label.c_str(), -1.0f, 0.0f))
            dispatchChange(*opt, opt->boolValue, opt->floatValue, opt->intValue, opt->stringValue);
        if (!opt->tooltip.empty())
            ui.Tooltip(opt->tooltip.c_str());
        if (disabled)
            ui.EndDisabled();
        ui.PopId();
    };

    ui.PushId("retopo_properties");

    const clay::ext::CanvasState probe = ui.CanvasBegin(
        "##retopo_width_probe", 0.0f, 1.0f, Color4{0.0f, 0.0f, 0.0f, 0.0f});
    if (probe.active)
        ui.CanvasEnd();
    const float availWidth = probe.size.x > 1.0f ? probe.size.x : 320.0f;

    DrawRetopoMessageBox(
        ui,
        "retopo_experimental",
        "Experimental: This tool is under construction and will change in a future release with no expectation of backwards compatibility.",
        RetopoMsgMode::Error,
        availWidth);
    ui.Spacing();

    subsection("Solver");
    row("solver_mode");

    if (IsFieldGuidedMode()) {
        subsection("Guides");
        row("field_guide_mode");

        subsection("Mesh Density");
        row("auto_spacing");
        if (find("auto_spacing_status")) {
            char spacingValue[64];
            std::snprintf(spacingValue, sizeof(spacingValue), "%.4g world units",
                          static_cast<double>(settings_.sampleSpacing));
            ui.Text("Base Edge Size");
            ui.SameLine();
            ui.TextColored(kThemeTextDim, spacingValue);
        } else {
            row("spacing");
        }
        row("adaptive_density");
        row("guide_strength");
    } else {
        subsection("Stroke");
        row("stroke_mode");

        subsection("Mesh Density");
        row("resolution_mode");
        row("auto_spacing");
        if (find("auto_spacing_status")) {
            const bool adaptiveMode =
                settings_.resolutionMode == RetopoResolutionMode::AdaptiveError;
            char spacingValue[64];
            std::snprintf(spacingValue, sizeof(spacingValue), "%.4g world units",
                          static_cast<double>(adaptiveMode ? settings_.surfaceError
                                                           : settings_.sampleSpacing));
            ui.Text(adaptiveMode ? "Surface Tolerance" : "Edge Spacing");
            ui.SameLine();
            ui.TextColored(kThemeTextDim, spacingValue);
        } else if (settings_.resolutionMode == RetopoResolutionMode::AdaptiveError) {
            row("surface_error");
            row("min_edge_length");
            row("max_edge_length");
        } else {
            row("spacing");
        }

        subsection("Symmetry");
        row("symmetry_enabled");
        row("symmetry_axis");
        row("symmetry_direction");
    }

    const ToolOptionValue* selection = find("guide_selection");
    const ToolOptionValue* edges = find("guide_edges_per_curve");
    const ToolOptionValue* density = find("guide_density");
    if (selection && edges && density) {
        subsection("Selected Curves");
        const int columns = std::min(3, std::max(1, static_cast<int>(availWidth / 118.0f)));
        if (ui.BeginTable("retopo_selected_curve_stats", columns)) {
            const std::array<const ToolOptionValue*, 3> items{selection, edges, density};
            for (size_t i = 0; i < items.size(); ++i) {
                const int col = static_cast<int>(i) % columns;
                if (col == 0)
                    ui.TableNextRow();
                if (ui.TableSetColumnIndex(col)) {
                    ui.Text(items[i]->stringValue.c_str());
                    ui.TextColored(kThemeTextDim, items[i]->label.c_str());
                }
            }
            ui.EndTable();
        }
        ui.Spacing();
        buttonRow("Density", "reset_guide_divisions");
        buttonRow("Loop", "offset_selected_loop");
        buttonRow("Cap", "toggle_loop_cap");
    }

    subsection("Actions");
    buttonRow("Tube Guides", "generate_tube_guides");
    buttonRow("Guides", "clear");
    buttonRow("Mesh", "bake_mesh");

    ui.Spacing();
    ui.PushId("retopo_advanced");
    if (ui.CollapsingHeader("Advanced", false)) {
        subsection("Snapping");
        row("snap");
        subsection("Mesh Quality");
        row("mesh_relax_passes");
        row("mesh_relax_strength");
        subsection("Display");
        row("depth_bias_multiplier");
        subsection("Details");
        row("definition");
    }
    ui.PopId();

    RetopoMsgMode unifiedMode = RetopoMsgMode::Info;
    std::string unifiedMessage;
    const auto appendLine = [&](const std::string& line) {
        if (line.empty())
            return;
        if (!unifiedMessage.empty())
            unifiedMessage += "\n";
        unifiedMessage += line;
    };
    const ToolOptionValue* meshStatus = find("mesh_status");
    const ToolOptionValue* tubeWarning = find("tube_guides_warning");
    const ToolOptionValue* selectionHint = find("guide_selection_hint");

    if (meshStatus) {
        switch (meshPreview_.Result().statusSeverity) {
        case RetopoMeshStatusSeverity::Info:
            break;
        case RetopoMeshStatusSeverity::Warning:
            unifiedMode = RetopoMsgMode::Warning;
            break;
        case RetopoMeshStatusSeverity::Error:
            unifiedMode = RetopoMsgMode::Error;
            break;
        }
        appendLine(meshStatus->label);
    }
    if (tubeWarning) {
        if (unifiedMode == RetopoMsgMode::Info)
            unifiedMode = RetopoMsgMode::Warning;
        appendLine(tubeWarning->label);
    }
    if (unifiedMode == RetopoMsgMode::Info && selectionHint) {
        appendLine(selectionHint->label);
    }
    if (unifiedMessage.empty()) {
        unifiedMessage = "Draw guides on a mesh to preview quad topology.";
    }
    ui.Spacing();
    DrawRetopoMessageBox(ui, "retopo_status", unifiedMessage, unifiedMode, availWidth);

    ui.PopId();
    return true;
}

std::string RetopoTool::QueryToolDebugStateJson() const {
    Json selectedGuides = Json::Array();
    for (int id : selectedGuideIds_)
        selectedGuides.Push(Json(id));
    Json root = Json::Object();
    root["tool"] = "retopo";
    root["awaitingLaunchDecision"] = IsAwaitingLaunchDecision();
    root["awaitingDefinitionDecision"] = IsAwaitingDefinitionDecision();
    root["definitionRecoveryError"] = DefinitionRecoveryError();
    root["tubeGuideGenerationError"] = TubeGuideGenerationError();
    root["selectedGuideIds"] = std::move(selectedGuides);
    return StringifyJson(root, false);
}

void RetopoTool::OnOptionChanged(const std::string& optionId,
                                 const ClayToolOptionDesc& value,
                                 const ToolHost& toolHost) {
    const std::string strVal = value.string_value ? std::string(value.string_value) : std::string{};
    if (optionId == "definition_choice") {
        (void)ChooseDefinition(strVal, &toolHost);
        return;
    }
    if (optionId == "launch_mode") {
        (void)ChooseLaunchMode(strVal, &toolHost, nullptr);
        return;
    }
    if (IsAwaitingLaunchDecision() && optionId != "cancel")
        return;
    if (optionId == "cancel") {
        if (!toolHost.InvokeStandardToolAction("cancel")) {
            CancelToolSession(toolHost);
            DoneTool(&toolHost);
        }
        return;
    }
    if (optionId == "stroke_mode") {
        strokeMode_ = strVal == "Spine" ? StrokeMode::Spine : StrokeMode::Path;
        SetStatus(&toolHost,
                  strokeMode_ == StrokeMode::Spine
                      ? "Retopo: Spine mode (drag along fingers/limbs to emit orthogonal loops; hold Shift on mesh for Path)."
                      : "Retopo: Path mode (drag on mesh to draw curves; hold Shift on mesh for Spine).");
        return;
    }
    if (optionId == "field_guide_mode") {
        fieldGuideMode_ =
            strVal == "Hard Edge" ? FieldGuideMode::HardEdge : FieldGuideMode::FlowGuide;
        SetStatus(&toolHost,
                  fieldGuideMode_ == FieldGuideMode::HardEdge
                      ? "Retopo: Hard Edge mode (drag or slice for exact edge constraints; hold Shift for Flow Guide; Ctrl+click deletes)."
                      : "Retopo: Flow Guide mode (drag or slice to steer quad flow; hold Shift for Hard Edge; Ctrl+click deletes).");
        return;
    }
    if (!RequireDefinitionForEditing(&toolHost))
        return;
    if (optionId == "reset_guide_divisions") {
        if (gesture_ != Gesture::None)
            return;
        const Snapshot before = guides_.CaptureSnapshot();
        for (int id : selectedGuideIds_) {
            if (Segment* segment = guides_.FindSegment(id))
                segment->divisions = 0;
        }
        CommitGuideEdit(before,
                        !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                        "Reset Retopo Guide Divisions to Auto",
                        &toolHost);
        return;
    }
    if (optionId == "offset_selected_loop") {
        if (gesture_ == Gesture::None) {
            if (const int loopId = ActiveSelectedLoopId(); loopId > 0)
                BeginOffsetLoop(loopId, lastCursorLocal_, &toolHost);
        }
        return;
    }
    if (optionId == "toggle_loop_cap") {
        if (gesture_ == Gesture::None) {
            if (const int loopId = ActiveSelectedLoopId(); loopId > 0) {
                const Snapshot before = guides_.CaptureSnapshot();
                if (guides_.ToggleLoopCap(loopId))
                    CommitGuideEdit(before, true, "Toggle Retopo Loop Cap", &toolHost);
            }
        }
        return;
    }
    if (optionId == "generate_tube_guides") {
        if (gesture_ == Gesture::None)
            GenerateTubeGuides(&toolHost);
        return;
    }

    ChangeOption(optionId, value, &toolHost);
    if (optionId == "apply" || optionId == "bake_mesh" || optionId == "clear")
        return;
    if (!definitionId_.empty() && !PersistDefinition(&toolHost))
        (void)LoadDefinition(&toolHost);
}

void RetopoTool::ChangeOption(const std::string& optionId,
                              const ClayToolOptionDesc& value,
                              const ToolHost* toolHost) {
    struct HotStateSync {
        const RetopoTool* self;
        ~HotStateSync() { self->CacheHotState(); }
    } syncHot{this};
    auto rebuildGuidesAndPreview = [&]() {
        guides_.RebuildAllSegments();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
    };
    auto roundedInt = [](float number) {
        return static_cast<int>(std::lround(number));
    };
    const std::string strVal = value.string_value ? std::string(value.string_value) : std::string{};

    if (optionId == "solver_mode") {
        settings_.solverMode = strVal == "Field Guided"
            ? RetopoSolverMode::FieldGuided
            : RetopoSolverMode::ManualPatch;
        SyncResolutionSettingsToMesh();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
        EnsureMeshPreview();
        SetStatus(toolHost,
                  IsFieldGuidedMode()
                      ? "Retopo: Field Guided solver active (LMB drag = Flow Guide, Shift+LMB = Hard Edge, Ctrl+click = delete)."
                      : "Retopo: Manual Patch solver active.");
        return;
    }
    if (optionId == "adaptive_density") {
        settings_.adaptiveDensity = std::clamp(value.float_value, 0.0f, 1.0f);
        SyncResolutionSettingsToMesh();
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "guide_strength") {
        settings_.guideStrength = std::clamp(value.float_value, 0.05f, 1.0f);
        SyncResolutionSettingsToMesh();
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "symmetry_enabled") {
        symmetry_.enabled = value.bool_value != CLAY_FALSE;
        SyncHostSymmetryFromTool();
        UpdateActiveBoundaryConstraints();
        if (symmetry_.enabled)
            CommitSymmetryConstraintEdit("Apply Retopo Symmetry Constraint", toolHost);
        renderer_.MarkDirty();
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "symmetry_axis") {
        symmetry_.axis = RetopoSymmetryAxisFromToken(strVal);
        SyncHostSymmetryFromTool();
        UpdateActiveBoundaryConstraints();
        CommitSymmetryConstraintEdit("Apply Retopo Symmetry Axis", toolHost);
        renderer_.MarkDirty();
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "symmetry_direction") {
        symmetry_.direction = strVal == "Negative (-)"
            ? RetopoSymmetryDirection::NegativeToPositive
            : RetopoSymmetryDirection::PositiveToNegative;
        UpdateActiveBoundaryConstraints();
        CommitSymmetryConstraintEdit("Apply Retopo Symmetry Direction", toolHost);
        renderer_.MarkDirty();
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "resolution_mode") {
        settings_.resolutionMode = strVal == "Adaptive Error"
            ? RetopoResolutionMode::AdaptiveError
            : RetopoResolutionMode::Uniform;
        SyncResolutionSettingsToMesh();
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "auto_spacing") {
        settings_.autoSpacing = value.bool_value != CLAY_FALSE;
        if (settings_.autoSpacing)
            settings_.sampleSpacing = projector_.DefaultWorldSpacing();
        SyncResolutionSettingsToMesh();
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "spacing") {
        settings_.sampleSpacing = std::max(value.float_value, 1.0e-5f);
        settings_.autoSpacing = false;
        SyncResolutionSettingsToMesh();
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "surface_error") {
        settings_.surfaceError = std::max(value.float_value, 1.0e-6f);
        settings_.autoSpacing = false;
        SyncResolutionSettingsToMesh();
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "min_edge_length") {
        settings_.minEdgeLength = std::max(value.float_value, 0.0f);
        settings_.autoSpacing = false;
        SyncResolutionSettingsToMesh();
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "max_edge_length") {
        settings_.maxEdgeLength = std::max(value.float_value, 0.0f);
        settings_.autoSpacing = false;
        SyncResolutionSettingsToMesh();
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "snap") {
        settings_.snapPixels = value.float_value;
        return;
    }
    if (optionId == "draw_filter") {
        settings_.drawFilterPixels = value.float_value;
        return;
    }
    if (optionId == "simplify") {
        settings_.simplifyToleranceScale = value.float_value;
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "smooth_passes") {
        settings_.strokeSmoothIterations = roundedInt(value.float_value);
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "smooth_strength") {
        settings_.strokeSmoothStrength = value.float_value;
        rebuildGuidesAndPreview();
        return;
    }
    if (optionId == "corner_angle") {
        settings_.cornerAngleDegrees = value.float_value;
        return;
    }
    if (optionId == "max_curvature") {
        settings_.maxSegmentCurvatureDegrees = value.float_value;
        return;
    }
    if (optionId == "depth_bias_multiplier") {
        settings_.depthBiasMultiplier = value.float_value;
        meshSettings_.depthBias = DepthBias();
        return;
    }
    if (optionId == "mesh_relax_passes") {
        meshSettings_.relaxIterations = std::clamp(static_cast<int>(value.int_value), 0, 100);
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "mesh_relax_strength") {
        meshSettings_.relaxStrength = value.float_value;
        MarkMeshPreviewDirty();
        return;
    }
    if (optionId == "bake_mesh") {
        (void)BakeMeshPreview(toolHost);
        return;
    }
    if (optionId == "apply") {
        if (toolHost)
            ApplyToolSession(*toolHost);
        return;
    }
    if (optionId == "clear") {
        if (guides_.HasUserCurves()) {
            const Snapshot before = guides_.CaptureSnapshot();
            guides_.ClearUserGuides();
            CommitGuideEdit(before, true, "Clear Retopo Guides", toolHost);
        }
        return;
    }
}

void RetopoTool::CollectHotkeyHints(std::vector<HotkeyHintSpec>& hints) const {
    if (IsFieldGuidedMode()) {
        hints.push_back({"retopo.flowGuide", {}, {}, "Draw Flow Guide", "Mouse",
                         "Drag on the mesh to draw a soft Flow Guide (amber) that steers the cross-field direction.",
                         "LMB drag on mesh", 0, true, {}});
        hints.push_back({"retopo.hardEdge", {}, {}, "Draw Hard Edge", "Mouse",
                         "Hold Shift (or toggle Hard Edge) and drag on the mesh to place an exact Hard Edge constraint (emerald).",
                         "Shift + LMB drag on mesh", 1, true, {}});
        hints.push_back({"retopo.slice", {}, {}, "Slice Flow Guide Loop", "Mouse",
                         "Drag across the mesh from empty space to slice a soft Flow Guide loop (hold Shift or toggle Hard Edge for a Hard Edge loop).",
                         "LMB / Shift + LMB drag from empty space", 2, true, {}});
        hints.push_back({"retopo.deleteGuide", {}, {}, "Delete Guide", "Mouse",
                         "Ctrl+click any Flow Guide or Hard Edge to delete it.",
                         "Ctrl + click", 3, true, {}});
        hints.push_back({"retopo.marqueeGuides", {}, {}, "Marquee Guides", "Mouse",
                         "Shift-drag from empty viewport space to marquee-select visible guides.",
                         "Shift + LMB drag (empty space)", 4, true, {}});
        return;
    }
    hints.push_back({"retopo.draw", {}, {}, "Draw Path / Spine", "Mouse",
                     "Draw a guide path or appendage spine (switch in Property Editor or hold Shift on bare mesh to temporarily swap modes).",
                     "LMB / Shift+LMB drag on mesh", 0, true, {}});
    hints.push_back({"retopo.slice", {}, {}, "Slice Flow Loop", "Mouse",
                     "Drag across the mesh from empty space to slice a closed flow loop around the frontmost surface (Ctrl+Shift slices all layers).",
                     "LMB drag from empty space", 1, true, {}});
    hints.push_back({"retopo.dragPole", {}, {}, "Steer Pole Target", "Mouse",
                     "Drag a 3- or 5-valence pole indicator on the preview mesh to guide topology flow; Ctrl+click resets.",
                     "LMB drag pole dot", 2, true, {}});
    hints.push_back({"retopo.offsetLoop", {}, {}, "Offset Concentric Loop", "Keyboard",
                     "Create a parallel concentric loop (e.g. eye or mouth strip) from the selected or hovered loop.",
                     "O", 2, true, {}});
    hints.push_back({"retopo.cyclePattern", {}, {}, "Cycle Patch Pattern", "Keyboard",
                     "Cycle valid quad pattern orientations on the hovered patch.",
                     "Tab", 3, true, {}});
    hints.push_back({"retopo.toggleCorner", {}, {}, "Toggle Smooth / Corner", "Keyboard",
                     "Cycle the hovered anchor between Auto, Smooth (straight flow), and Corner.",
                     "C", 3, true, {}});
    hints.push_back({"retopo.toggleLoopCap", {}, {}, "Toggle Loop Cap", "Keyboard",
                     "Toggle explicit quad-capping vs open hole on a terminal loop.",
                     "K", 3, true, {}});
    hints.push_back({"retopo.selectLoop", {}, {}, "Select Whole Loop", "Mouse",
                     "Select all arcs belonging to the same flow loop.",
                     "Double-click / L", 3, true, {}});
    hints.push_back({"retopo.editAnchor", {}, {}, "Move Anchor / Slide Loop", "Mouse",
                     "Shift-drag an anchor to move/merge, a selected loop to slide it, or a curve to nudge it.",
                     "Shift + LMB drag", 4, true, {}});
    hints.push_back({"retopo.marqueeGuides", {}, {}, "Marquee Guides", "Mouse",
                     "Shift-drag from empty viewport space to marquee-select visible curves.",
                     "Shift + LMB drag (empty space)", 4, true, {}});
    hints.push_back({"retopo.deleteGuide", {}, {}, "Delete / Suppress", "Mouse",
                     "Delete an anchor/span, suppress a patch, or reset a pinned pole target.",
                     "Ctrl + click", 5, true, {}});
}

bool RetopoTool::IsActive() const {
    return gesture_ != Gesture::None || guides_.HasUserCurves() ||
           !activeOutputMeshId_.empty();
}

bool RetopoTool::ResolveDefinitionBindings(Snapshot& snapshot) {
    const std::shared_ptr<const RetopoMeshIndex> mesh = ActiveOutputMesh(false);
    const std::vector<BoundaryConstraint> constraints =
        mesh ? ExtractBoundaryConstraints(*mesh, ReadRetopoBakedFaces(*mesh, definitionId_))
             : std::vector<BoundaryConstraint>{};
    const float tolerance = std::max(settings_.sampleSpacing * 0.001f, 1.0e-5f);
    auto bind = [&](SurfacePoint& point) -> bool {
        for (const BoundaryConstraint& c : constraints) {
            if (DistanceSq(point.world, c.a.world) <= tolerance * tolerance) {
                point = c.a;
                return true;
            }
            if (DistanceSq(point.world, c.b.world) <= tolerance * tolerance) {
                point = c.b;
                return true;
            }
        }
        for (const BoundaryConstraint& c : constraints) {
            const Vec3 ab = c.b.world - c.a.world;
            if (ab.LengthSq() <= 1.0e-12f)
                continue;
            const float t = std::clamp((point.world - c.a.world).Dot(ab) / ab.LengthSq(), 0.0f, 1.0f);
            if (DistanceSq(point.world, c.a.world + ab * t) > tolerance * tolerance)
                continue;
            point.boundaryEdge = c.edge;
            point.boundaryEdgeT = t;
            point.objectId = mesh->ObjectId();
            return true;
        }
        return false;
    };
    for (Anchor& anchor : snapshot.anchors) {
        if (!anchor.boundary)
            continue;
        const bool authored = std::any_of(
            snapshot.segments.begin(), snapshot.segments.end(),
            [&](const Segment& segment) {
                return segment.patchGraph &&
                       (segment.anchorA == anchor.id || segment.anchorB == anchor.id);
            });
        if (!bind(anchor.point) && authored)
            return false;
        anchor.boundaryVertex = anchor.point.boundaryVertex;
        anchor.boundaryEdge = anchor.point.boundaryEdge;
        anchor.boundaryEdgeT = anchor.point.boundaryEdgeT;
    }
    for (Segment& segment : snapshot.segments) {
        if (!segment.boundary || !segment.patchGraph)
            continue;
        for (SurfacePoint& point : segment.controls) {
            if (!bind(point))
                return false;
        }
        if (segment.controls.size() == 2u &&
            segment.controls.front().boundaryEdge == segment.controls.back().boundaryEdge) {
            segment.boundaryEdge = segment.controls.front().boundaryEdge;
            segment.boundaryT0 = segment.controls.front().boundaryEdgeT;
            segment.boundaryT1 = segment.controls.back().boundaryEdgeT;
        }
    }
    return true;
}

bool RetopoTool::LoadDefinition(const ToolHost* toolHost) {
    if (definitionId_.empty())
        return false;
    ClearTubeGuideWarning();

    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available() || !IsRetopoDefinitionPrimPath(scene, definitionId_)) {
        SuspendMissingDefinition(toolHost);
        return false;
    }

    try {
        RetopoDefinition next = ReadRetopoDefinition(scene, nullptr, definitionId_.c_str());
        const RetopoDefinition stored = next;
        if (!next.outputMeshId.empty() && !IsMeshPrimPath(scene, next.outputMeshId)) {
            if (next.editMesh)
                throw std::runtime_error("Retopo edit target is missing.");
            next.outputMeshId.clear();
        }
        // Cancel can restore an older definition binding while keeping its bake.
        if (next.outputMeshId.empty()) {
            if (auto meshPaths = scene.ListPrimsOfType(nullptr, "mesh"); meshPaths) {
                for (const std::string& meshPath : meshPaths.Value()) {
                    if (HasRetopoBakeSubset(scene, meshPath, definitionId_)) {
                        next.outputMeshId = meshPath;
                        break;
                    }
                }
            }
        }
        if (activeOutputMeshId_ != next.outputMeshId)
            RestoreHiddenOutputMeshes();
        activeOutputMeshId_ = next.outputMeshId;
        activeOutputMeshStamp_ =
            activeOutputMeshId_.empty() ? RetopoMeshStamp{}
                                        : RetopoMeshCache::QueryStamp(activeOutputMeshId_);
        settings_ = next.settings;
        meshSettings_ = next.meshSettings;
        symmetry_ = next.symmetry;
        std::string symmetryReference = next.editMesh
            ? next.outputMeshId
            : (next.referenceMeshIds.empty() ? std::string{} : next.referenceMeshIds.front());
        if (symmetryReference.empty()) {
            for (const Anchor& anchor : next.guides.anchors) {
                if (!anchor.point.objectId.empty()) {
                    symmetryReference = anchor.point.objectId;
                    break;
                }
            }
        }
        BindSymmetryReference(std::move(symmetryReference));
        Snapshot snapshot = next.guides;
        if (!ResolveDefinitionBindings(snapshot)) {
            throw std::runtime_error(
                "Retopo boundary attachments no longer match the output mesh. Stored guides were preserved.");
        }
        definition_ = stored;
        guides_.RestoreSnapshot(snapshot);
        std::vector<std::string> references = definition_.referenceMeshIds;
        const auto addReference = [&](const SurfacePoint& point) {
            if (!point.objectId.empty() && point.objectId != activeOutputMeshId_ &&
                std::find(references.begin(), references.end(), point.objectId) == references.end()) {
                references.push_back(point.objectId);
            }
        };
        for (const Anchor& anchor : snapshot.anchors)
            addReference(anchor.point);
        for (const Segment& segment : snapshot.segments) {
            for (const SurfacePoint& point : segment.controls)
                addReference(point);
        }
        projector_.SetReferenceObjectIds(std::move(references));
        projector_.SetExcludedObjectId(activeOutputMeshId_);
        if (settings_.autoSpacing)
            settings_.sampleSpacing = projector_.DefaultWorldSpacing();
        SyncResolutionSettingsToMesh();
        guides_.RebuildAllSegments();
        UpdateActiveBoundaryConstraints();
        HideActiveOutputMeshForTool();
        CaptureDefinitionWatch();
        definitionMissing_ = false;
        awaitingDefinitionDecision_ = false;
        definitionRecoveryError_.clear();
        CloseRetopoModal("retopo.definition");
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
        return true;
    } catch (const std::exception& e) {
        guides_.Clear();
        meshPreview_.Clear();
        meshingSnapshotValid_ = false;
        renderer_.MarkDirty();
        CaptureDefinitionWatch();
        definitionRecoveryError_ = e.what();
        SetStatus(toolHost, e.what(), CLAY_SEVERITY_WARNING);
        return false;
    }
}

void RetopoTool::SuspendMissingDefinition(const ToolHost* toolHost) {
    RestoreHiddenOutputMeshes();
    ClearTransientState();
    bakedMeshOverlay_.Clear();
    activeOutputMeshId_.clear();
    activeOutputMeshStamp_ = {};
    projector_.SetExcludedObjectId({});
    definitionMissing_ = true;
    CaptureDefinitionWatch();
    SetStatus(toolHost,
              "Retopo definition removed. Select or create a definition on your next edit.");
}

bool RetopoTool::RequireDefinitionForEditing(const ToolHost* toolHost) {
    if (DefinitionChangedExternally() && !persistingDefinition_ &&
        !LoadDefinition(toolHost) && !definitionMissing_) {
        return false;
    }
    if (!definitionMissing_)
        return true;
    if (!awaitingDefinitionDecision_) {
        awaitingDefinitionDecision_ = true;
        const auto* uiApi = GetRetopoHost().uiApi;
        if (!uiApi || !uiApi->open_action_modal ||
            uiApi->open_action_modal("retopo.definition", "{}") != CLAY_OK) {
            awaitingDefinitionDecision_ = false;
        }
    }
    return false;
}

bool RetopoTool::ChooseDefinition(std::string_view choice,
                                  const ToolHost* toolHost) {
    if (!awaitingDefinitionDecision_)
        return false;
    definitionRecoveryError_.clear();
    if (choice == "cancel") {
        awaitingDefinitionDecision_ = false;
        CloseRetopoModal("retopo.definition");
        return true;
    }
    const Scene scene = GetRetopoHost().Scene();
    const std::string previousId = definitionId_;
    if (choice == "create") {
        if (definition_.editMesh &&
            (!scene.Available() || !IsMeshPrimPath(scene, definition_.outputMeshId))) {
            definitionRecoveryError_ =
                "The original Edit Mesh target is missing. Select another definition or cancel.";
            return false;
        }
        definitionId_.clear();
        activeOutputMeshId_ = definition_.editMesh ? definition_.outputMeshId : std::string{};
        activeOutputMeshStamp_ =
            activeOutputMeshId_.empty() ? RetopoMeshStamp{}
                                        : RetopoMeshCache::QueryStamp(activeOutputMeshId_);
        projector_.SetReferenceObjectIds(definition_.referenceMeshIds);
        projector_.SetExcludedObjectId(activeOutputMeshId_);
        RefreshActiveBoundaryConstraints();
        if (!PersistDefinition(toolHost)) {
            definitionId_ = previousId;
            activeOutputMeshId_.clear();
            activeOutputMeshStamp_ = {};
            projector_.SetExcludedObjectId({});
            guides_.Clear();
            definitionRecoveryError_ =
                "Could not create the Retopo definition. Check the status message and try again.";
            return false;
        }
        CaptureDefinitionWatch();
        definitionMissing_ = false;
        awaitingDefinitionDecision_ = false;
        CloseRetopoModal("retopo.definition");
        HideActiveOutputMeshForTool();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
    } else {
        const std::string chosenId(choice);
        if (!scene.Available() || !IsRetopoDefinitionPrimPath(scene, chosenId)) {
            definitionRecoveryError_ =
                "The selected definition no longer exists. Choose another definition or create a new one.";
            return false;
        }
        definitionId_ = chosenId;
        if (!LoadDefinition(toolHost)) {
            const std::string error = definitionRecoveryError_;
            definitionId_ = previousId;
            SuspendMissingDefinition(toolHost);
            definitionRecoveryError_ =
                error.empty()
                    ? "The selected definition could not be opened. Choose another definition."
                    : error;
            return false;
        }
    }
    if (const Selection selection = GetRetopoHost().Selection()) {
        (void)selection.SetSelectedObjects({}, CLAY_SEL_OP_REPLACE, nullptr);
        (void)selection.ClearHover();
    }
    SetStatus(toolHost, "Retopo definition ready. Continue editing guides.");
    return true;
}

bool RetopoTool::PersistDefinition(const ToolHost* toolHost) {
    if (persistingDefinition_)
        return false;
    if (definitionMissing_ && !definitionId_.empty())
        return false;
    if (DefinitionChangedExternally()) {
        SetStatus(toolHost,
                  "Retopo definition changed outside this edit. Reload before editing.",
                  CLAY_SEVERITY_WARNING);
        return false;
    }
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return false;

    RetopoDefinition next = definition_;
    next.guides = guides_.CaptureSnapshot();
    next.outputMeshId = activeOutputMeshId_;
    next.settings = settings_;
    next.meshSettings = meshSettings_;
    next.meshSettings.edgeLength = settings_.sampleSpacing;
    next.meshSettings.resolutionMode = settings_.resolutionMode;
    next.meshSettings.surfaceError = settings_.surfaceError;
    next.meshSettings.minEdgeLength = settings_.minEdgeLength;
    next.meshSettings.maxEdgeLength = settings_.maxEdgeLength;
    next.meshSettings.solverMode = settings_.solverMode;
    next.meshSettings.adaptiveDensity = settings_.adaptiveDensity;
    next.meshSettings.guideStrength = settings_.guideStrength;

    const bool create = definitionId_.empty();
    if (create && next.referenceMeshIds.empty() && !projector_.ReferenceObjectIds().empty())
        next.referenceMeshIds = projector_.ReferenceObjectIds();
    next.symmetry = symmetry_;
    if (!create && RetopoDefinitionsExactlyEqual(definition_, next))
        return true;

    Json value;
    try {
        ValidateRetopoDefinition(next);
        value = RetopoDefinitionValue(next);
    } catch (const std::exception& e) {
        SetStatus(toolHost, e.what(), CLAY_SEVERITY_WARNING);
        return false;
    }

    std::string id = definitionId_;
    if (create) {
        std::string parent =
            activeOutputMeshId_.empty() ? std::string("/World") : ParentPrimPathOf(activeOutputMeshId_);
        if (parent != "/" && !scene.FindPrim(nullptr, parent.c_str()))
            parent = "/";

        std::vector<std::string> meshPaths;
        if (auto meshes = scene.ListPrimsOfType(nullptr, "mesh"); meshes)
            meshPaths = std::move(meshes.Value());

        const auto pathIsClaimed = [&](const std::string& candidate) -> bool {
            if (scene.FindPrim(nullptr, candidate.c_str()))
                return true;
            for (const std::string& meshPath : meshPaths) {
                if (HasRetopoBakeSubset(scene, meshPath, candidate))
                    return true;
            }
            return false;
        };

        std::string path = JoinPrimPath(parent, "RetopoDefinition");
        for (int suffix = 1; pathIsClaimed(path); ++suffix) {
            path = JoinPrimPath(parent, "RetopoDefinition_" + std::to_string(suffix));
        }
        id = path;
    }

    Json args = Json::Object();
    args["definitionId"] = id;
    args["definition"] = std::move(value);
    if (!create)
        args["expectedDefinition"] = RetopoDefinitionValue(definition_);

    Json resultJson;
    std::string err;
    persistingDefinition_ = true;
    const bool ok = ExecuteHostCommand(
        toolHost,
        create ? "mesh.createRetopoDefinition" : "mesh.setRetopoDefinition",
        args,
        &resultJson,
        &err);
    persistingDefinition_ = false;
    if (!ok) {
        SetStatus(toolHost, err.empty() ? "Failed to save Retopo definition." : err,
                  CLAY_SEVERITY_WARNING);
        return false;
    }

    definitionId_ = id;
    if (const Json* defVal = resultJson.Get("definition")) {
        try {
            definition_ = DecodeRetopoDefinition(*defVal);
        } catch (...) {
            definition_ = ReadRetopoDefinition(scene, nullptr, definitionId_.c_str());
        }
    } else {
        definition_ = ReadRetopoDefinition(scene, nullptr, definitionId_.c_str());
    }
    CaptureDefinitionWatch();
    CacheHotState();
    return true;
}

void RetopoTool::ClearTransientState() {
    ClearTubeGuideWarning();
    ClearGesture();
    selectedGuideIds_.clear();
    guides_.Clear();
    densityBaselineCounts_.clear();
    densityViewportPickId_ = 0u;
    densityFactor_ = 1.0f;
    strokes_.Clear();
    renderer_.Clear();
    meshPreview_.Clear();
    meshingSnapshotValid_ = false;
    hasTubeGuideBands_ = false;
    hover_.Clear();
    symmetryGuideObjectId_.clear();
    symmetryGuideSurfacePoint_.reset();
    meshingSnapshot_ = {};
    meshingSnapshotError_.clear();
}

void RetopoTool::ClearGesture() {
    if (densityBefore_) {
        guides_.RestoreSnapshot(*densityBefore_);
        densityBefore_.reset();
        densityFactor_ = densityEntryFactor_;
        MarkDivisionPreviewDirty();
    }
    if (poleDragBefore_) {
        guides_.RestoreSnapshot(*poleDragBefore_);
        poleDragBefore_.reset();
        guides_.ApplyPatchOverrides(meshingSnapshot_.faces);
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
    }
    if (slideLoopBefore_) {
        guides_.RestoreSnapshot(*slideLoopBefore_);
        slideLoopBefore_.reset();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
    }
    pendingPickAnchor_ = -1;
    pendingPickGuide_ = -1;
    pendingPickHit_.reset();
    if (edits_.CancelGuideEdit(guides_)) {
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
    }
    gesture_ = Gesture::None;
    edits_.Clear();
    boundarySpan_.Clear();
    sliceGesture_.Clear();
    slicePreviewLoops_.clear();
    poleDragPatchId_ = -1;
    poleDragAnchorCycle_.clear();
    poleDragChanged_ = false;
    offsetLoopId_ = 0;
    offsetLoopSource_.clear();
    offsetLoopPreview_.clear();
    slideLoopId_ = 0;
    slideLoopOriginalAnchors_.clear();
    slideLoopOriginalControls_.clear();
    slideLoopChanged_ = false;
    marqueeGesture_.Clear();
    marqueeViewportPickId_ = 0u;
    spineRawPoints_.clear();
    spinePreview_ = {};
}

void RetopoTool::BeginPickedAnchorDrag(const ToolHost& toolHost) {
    auto resolveMesh = [&](const std::string& preferredId) -> std::shared_ptr<const RetopoMeshIndex> {
        if (!preferredId.empty()) {
            if (auto m = GetRetopoMeshCache().Acquire(preferredId, nullptr, true, true))
                return m;
        }
        if (const auto picked = projector_.PickSurface(projector_.ToViewportScreen(pointerDownLocal_))) {
            if (!picked->objectId.empty()) {
                if (auto m = GetRetopoMeshCache().Acquire(picked->objectId, nullptr, true, true))
                    return m;
            }
        }
        for (const std::string& refId : definition_.referenceMeshIds) {
            if (auto m = GetRetopoMeshCache().Acquire(refId, nullptr, true, true))
                return m;
        }
        return nullptr;
    };
    if (const Anchor* anchor = guides_.FindAnchor(pendingPickAnchor_)) {
        const std::shared_ptr<const RetopoMeshIndex> surfaceMesh =
            resolveMesh(anchor->point.objectId);
        if (edits_.BeginAnchorDrag(anchor->id, guides_, surfaceMesh)) {
            gesture_ = Gesture::DragAnchor;
            return;
        }
    }
    SetStatus(&toolHost,
              "Retopo corner could not prepare its source-surface curves.",
              CLAY_SEVERITY_WARNING);
    ClearGesture();
}

void RetopoTool::BeginPickedGuideDrag(const ViewportState& state,
                                      const ToolHost& toolHost) {
    if (!pendingPickAdditive_) {
        gesture_ = Gesture::DrawStroke;
        return;
    }
    const Segment* segment = guides_.FindSegment(pendingPickGuide_);
    if (segment && pendingPickHit_) {
        const int loopId = !segment->boundary
            ? (segment->loopId > 0 ? segment->loopId : (segment->closed ? segment->id : 0))
            : 0;
        if (loopId > 0) {
            const std::vector<int> loopSegs = guides_.SegmentIdsForLoop(loopId);
            const bool wholeLoopSelected = !loopSegs.empty() &&
                std::all_of(loopSegs.begin(), loopSegs.end(), [&](int id) {
                    return std::find(selectedGuideIds_.begin(), selectedGuideIds_.end(), id) !=
                           selectedGuideIds_.end();
                });
            if (wholeLoopSelected || (segment->closed && loopSegs.size() == 1u)) {
                if (BeginLoopSlide(loopId, projector_.ToViewportScreen(pointerDownLocal_)))
                    return;
            }
        }
        SurfacePoint startPoint = SampleSegmentSurfacePoint(*segment, pendingPickHit_->segmentT);
        startPoint.world = pendingPickHit_->world;
        auto findMesh = [&](const std::string& id) -> std::shared_ptr<const RetopoMeshIndex> {
            return !id.empty() ? GetRetopoMeshCache().Acquire(id, nullptr, true, true) : nullptr;
        };
        std::shared_ptr<const RetopoMeshIndex> surfaceMesh = findMesh(startPoint.objectId);
        if (!surfaceMesh) {
            for (const SurfacePoint& c : segment->controls) {
                if (auto m = findMesh(c.objectId)) {
                    surfaceMesh = std::move(m);
                    break;
                }
            }
        }
        if (!surfaceMesh) {
            if (const auto picked = projector_.PickSurface(projector_.ToViewportScreen(pointerDownLocal_))) {
                if (auto m = findMesh(picked->objectId)) {
                    surfaceMesh = std::move(m);
                    if (!startPoint.faceId.IsValid() && picked->faceId.IsValid())
                        startPoint.faceId = picked->faceId;
                }
            }
        }
        if (!surfaceMesh) {
            for (const std::string& refId : definition_.referenceMeshIds) {
                if (auto m = findMesh(refId)) {
                    surfaceMesh = std::move(m);
                    break;
                }
            }
        }
        if (edits_.BeginSegmentNudge(segment->id,
                                     projector_.ToViewportScreen(pointerDownLocal_),
                                     startPoint,
                                     pendingPickHit_->segmentT,
                                     guides_,
                                     projector_,
                                     surfaceMesh,
                                     state.camera,
                                     state.height)) {
            gesture_ = Gesture::NudgeSegment;
            return;
        }
    }
    SetStatus(&toolHost,
              "Retopo curve could not prepare its source surface.",
              CLAY_SEVERITY_WARNING);
    ClearGesture();
}

void RetopoTool::SelectGuide(int id, bool additive) {
    densityBaselineCounts_.clear();
    densityFactor_ = 1.0f;
    densityViewportPickId_ = hasLastViewport_ ? lastViewport_.viewport_id : 0u;
    if (!additive)
        selectedGuideIds_.clear();
    const auto at = std::find(selectedGuideIds_.begin(), selectedGuideIds_.end(), id);
    if (at != selectedGuideIds_.end())
        selectedGuideIds_.erase(at);
    else if (const Segment* segment = guides_.FindSegment(id); segment && !segment->boundary)
        selectedGuideIds_.push_back(id);
    std::sort(selectedGuideIds_.begin(), selectedGuideIds_.end());
    renderer_.MarkDirty();
}

void RetopoTool::FinishGuideMarquee(Vec2 screen, Vec2 local, const ViewportState& state) {
    marqueeGesture_.Update(screen, local, kClickMovementPixels);
    if (!marqueeAdditive_)
        selectedGuideIds_.clear();
    if (marqueeGesture_.moved) {
        const std::vector<int> picked = picker_.PickSegmentsInRectangle(
            guides_, projector_, marqueeGesture_.startLocal, local,
            state.camera, state.width, state.height);
        selectedGuideIds_.insert(selectedGuideIds_.end(), picked.begin(), picked.end());
        std::sort(selectedGuideIds_.begin(), selectedGuideIds_.end());
        selectedGuideIds_.erase(
            std::unique(selectedGuideIds_.begin(), selectedGuideIds_.end()),
            selectedGuideIds_.end());
    }
    densityBaselineCounts_.clear();
    densityFactor_ = 1.0f;
    densityViewportPickId_ = marqueeViewportPickId_;
    renderer_.MarkDirty();
}

void RetopoTool::PruneGuideSelection() {
    const size_t oldSize = selectedGuideIds_.size();
    std::erase_if(selectedGuideIds_, [&](int id) {
        const Segment* segment = guides_.FindSegment(id);
        return !segment || segment->boundary || !segment->patchGraph;
    });
    if (oldSize != selectedGuideIds_.size()) {
        densityBaselineCounts_.clear();
        densityFactor_ = 1.0f;
        renderer_.MarkDirty();
    }
}

int RetopoTool::ResolvedGuideDivisions(const Segment& segment) const {
    if (segment.divisions > 0)
        return segment.divisions;
    const auto at = meshPreview_.Result().guideDivisions.find(segment.id);
    if (at != meshPreview_.Result().guideDivisions.end())
        return at->second;
    const double estimate = EstimateRetopoSegmentDivisions(segment, meshSettings_);
    return std::clamp(
        static_cast<int>(std::round(std::min(4096.0, estimate))),
        segment.closed ? 4 : 1,
        4096);
}

bool RetopoTool::ApplyDivisionOverridesToMeshingSnapshot() {
    if (!meshingSnapshotValid_)
        return false;
    if (!meshingSnapshotError_.empty()) {
        meshingSnapshotValid_ = false;
        return false;
    }
    std::map<int, std::vector<size_t>> spans;
    for (size_t i = 0; i < meshingSnapshot_.segments.size(); ++i) {
        const int id = meshingSnapshot_.segments[i].sourceSegmentId;
        if (id > 0)
            spans[id].push_back(i);
    }
    std::vector<std::pair<size_t, int>> changes;
    for (const auto& [id, indices] : spans) {
        const Segment* source = guides_.FindSegment(id);
        if (!source)
            continue;
        std::vector<float> lengths;
        lengths.reserve(indices.size());
        for (size_t i : indices)
            lengths.push_back(PolylineLength(meshingSnapshot_.segments[i].renderPoints));
        const std::vector<int> counts =
            PartitionRetopoDivisions(source->divisions, lengths, meshingSnapshotError_);
        if (!meshingSnapshotError_.empty())
            return false;
        for (size_t i = 0; i < indices.size(); ++i)
            changes.emplace_back(indices[i], counts[i]);
    }
    for (const auto& [i, count] : changes)
        meshingSnapshot_.segments[i].divisions = count;
    return true;
}

void RetopoTool::MarkDivisionPreviewDirty() {
    meshPreview_.MarkDirty();
    (void)ApplyDivisionOverridesToMeshingSnapshot();
    renderer_.MarkDirty();
}

void RetopoTool::RefreshDensityBaseline() {
    densityBaselineCounts_.clear();
    densityFactor_ = 1.0f;
    for (int id : selectedGuideIds_) {
        if (const Segment* segment = guides_.FindSegment(id); segment && !segment->boundary)
            densityBaselineCounts_.emplace(id, ResolvedGuideDivisions(*segment));
    }
}

bool RetopoTool::BeginDensitySlider(const ClayToolPointerEvent& ev) {
    if (selectedGuideIds_.empty() || gesture_ != Gesture::None)
        return false;
    if (densityViewportPickId_ == 0u || ev.camera.viewport_id != densityViewportPickId_)
        return false;
    if (ev.camera.viewport_width < 160 || ev.camera.viewport_height < 120)
        return false;

    const float vw = static_cast<float>(ev.camera.viewport_width);
    const float vh = static_cast<float>(ev.camera.viewport_height);
    const float width = std::min(320.0f, vw - 32.0f);
    const float x = (vw - width) * 0.5f;
    const float y = vh - 108.0f;
    const float start = x + 24.0f;
    const float end = x + width - 24.0f;
    const float trackY = y + 58.0f;

    const Vec2 local(ev.viewport_pos);
    const bool inTrack = local.x >= start - 8.0f && local.x <= end + 8.0f &&
                         local.y >= trackY - 12.0f && local.y <= trackY + 12.0f;
    const bool inPanel = local.x >= x && local.x <= x + width &&
                         local.y >= y && local.y <= y + 84.0f;
    if (!inTrack && !inPanel)
        return false;
    if (!inTrack)
        return true;

    if (densityBaselineCounts_.empty())
        RefreshDensityBaseline();
    densityBefore_ = guides_.CaptureSnapshot();
    densityEntryFactor_ = densityFactor_;
    densityHadValidMesh_ =
        meshPreview_.HasMesh() && meshPreview_.Result().unsupportedRegionCount == 0;
    densityTrackStart_ = start;
    densityTrackEnd_ = end;
    densityViewportPickId_ = ev.camera.viewport_id;
    gesture_ = Gesture::AdjustDensity;
    UpdateDensitySlider(local);
    return true;
}

void RetopoTool::UpdateDensitySlider(Vec2 local) {
    if (!densityBefore_ || densityTrackEnd_ <= densityTrackStart_)
        return;
    const float t = std::clamp(
        (local.x - densityTrackStart_) / (densityTrackEnd_ - densityTrackStart_),
        0.0f,
        1.0f);
    if (!std::isfinite(t))
        return;
    densityFactor_ = std::exp2((t - 0.5f) * 6.0f);
    bool changed = false;
    for (const auto& [id, count] : densityBaselineCounts_) {
        if (Segment* segment = guides_.FindSegment(id)) {
            const Segment* entry = FindSegment(
                std::span<const Segment>(densityBefore_->segments), id);
            if (!entry)
                continue;
            const int divisions = std::abs(densityFactor_ - densityEntryFactor_) < 1.0e-5f
                ? entry->divisions
                : std::clamp(
                    static_cast<int>(std::round(static_cast<float>(count) * densityFactor_)),
                    segment->closed ? 4 : 1,
                    4096);
            changed = changed || divisions != segment->divisions;
            segment->divisions = divisions;
        }
    }
    if (changed)
        MarkDivisionPreviewDirty();
}

void RetopoTool::FinishDensitySlider(Vec2 local, const ToolHost& toolHost) {
    UpdateDensitySlider(local);
    EnsureMeshPreview(true);
    const RetopoMeshBuildResult& result = meshPreview_.Result();
    if (result.divisionsConflict || !meshingSnapshotError_.empty() ||
        (densityHadValidMesh_ && (result.unsupportedRegionCount > 0 || !result.HasMesh()))) {
        const std::string error = result.status;
        ClearGesture();
        EnsureMeshPreview();
        SetStatus(&toolHost, error, CLAY_SEVERITY_WARNING);
        return;
    }
    Snapshot before = std::move(*densityBefore_);
    densityBefore_.reset();
    ClearGesture();
    committingDivisions_ = true;
    CommitGuideEdit(before,
                    !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                    "Adjust Retopo Guide Divisions",
                    &toolHost,
                    true);
    committingDivisions_ = false;
}

void RetopoTool::ClearTransientHover() {
    hover_.Clear();
}

float RetopoTool::DepthBias() const {
    return kRetopoBaseClipDepthBias * settings_.depthBiasMultiplier;
}

void RetopoTool::CommitGuideEdit(const Snapshot& before,
                                 bool changed,
                                 const std::string& actionName,
                                 const ToolHost* toolHost,
                                 bool previewCurrent) {
    if (changed && !previewCurrent)
        MarkMeshPreviewDirty();
    if (changed)
        renderer_.MarkDirty();
    if (changed && !guides_.SnapshotEquals(before, guides_.CaptureSnapshot())) {
        const bool openedGroup = toolHost && toolHost->BeginHistoryGroup(actionName.c_str());
        const bool persisted = PersistDefinition(toolHost);
        if (!persisted) {
            guides_.RestoreSnapshot(before);
            MarkMeshPreviewDirty();
            renderer_.MarkDirty();
        }
        if (openedGroup)
            (void)toolHost->CloseHistoryGroup();
        if (persisted) {
            ClearTubeGuideWarning();
            hasTubeGuideBands_ = !FindRetopoTubeBands(guides_.CaptureSnapshot()).empty();
        }
    }
}

void RetopoTool::CommitGuideEdit(const RetopoEditCommit& commit,
                                 const ToolHost* toolHost) {
    CommitGuideEdit(commit.before, commit.changed, commit.actionName, toolHost);
}

void RetopoTool::ClearTubeGuideWarning() {
    tubeGuideGenerationError_.clear();
}

void RetopoTool::GenerateTubeGuides(const ToolHost* toolHost) {
    const Snapshot before = guides_.CaptureSnapshot();
    RetopoSurfaceProjector::PatchChartBatch charts(projector_);
    std::vector<RetopoBranchBridge> discoveredBranchBridges;
    auto findAnnulus = [&](const Snapshot& snap,
                           std::vector<std::pair<int, int>>& pairs,
                           std::string& err) {
        return charts.FindSurfaceAnnulusBands(snap, pairs, err, &discoveredBranchBridges);
    };
    auto findBranchBridges = [&](const Snapshot&,
                                 std::vector<RetopoBranchBridge>& bridges,
                                 std::string&) {
        bridges = discoveredBranchBridges;
        return true;
    };
    std::vector<RetopoTubeBand> bands = FindRetopoTubeBands(before);
    std::vector<std::pair<int, int>> surfaceBands;
    std::string surfaceErr;
    if (charts.FindSurfaceAnnulusBands(before, surfaceBands, surfaceErr, &discoveredBranchBridges)) {
        for (const auto& [a, b] : surfaceBands) {
            const RetopoTubeBand band{a, b};
            if (std::find(bands.begin(), bands.end(), band) == bands.end())
                bands.push_back(band);
        }
    }
    hasTubeGuideBands_ = !bands.empty() || !discoveredBranchBridges.empty();
    if (bands.empty() && discoveredBranchBridges.empty()) {
        ClearTubeGuideWarning();
        return;
    }
    std::string error;
    const Snapshot generated = BuildRetopoGuideNetworkSnapshot(
        before,
        [&](auto endpoints, auto& paths, auto& reason) {
            return charts.BuildSurfacePaths(endpoints, paths, reason);
        },
        error,
        [&](auto& network, auto& reason) {
            return charts.EmbedGuideNetwork(network, reason);
        },
        RetopoTubeGuideMode::Generate,
        bands,
        findAnnulus,
        findBranchBridges);
    if (!error.empty()) {
        tubeGuideGenerationError_ = error;
        SetStatus(toolHost, error, CLAY_SEVERITY_WARNING);
        return;
    }
    ClearTubeGuideWarning();
    guides_.RestoreSnapshot(generated);
    CommitGuideEdit(before,
                    !guides_.SnapshotEquals(before, generated),
                    "Generate Retopo Tube Guides",
                    toolHost);
}

void RetopoTool::MarkMeshPreviewDirty() {
    if (gesture_ != Gesture::AdjustDensity && !committingDivisions_) {
        densityBaselineCounts_.clear();
        densityFactor_ = 1.0f;
    }
    meshPreview_.MarkDirty();
    meshingSnapshotValid_ = false;
}

void RetopoTool::RebuildMeshingSnapshot(RetopoSurfaceProjector::PatchChartBatch& charts) {
    meshingSnapshotError_.clear();
    Snapshot source = guides_.CaptureSnapshot();
    hasTubeGuideBands_ = !FindRetopoTubeBands(source).empty();
    for (Segment& segment : source.segments)
        segment.sourceSegmentId = segment.id;
    std::string symmetryPreError;
    charts.AddSymmetryGuideSegments(
        source, symmetry_, SymmetryConstraintTolerance(), symmetryPreError);
    bool foundAutoAnnulus = false;
    std::vector<RetopoBranchBridge> discoveredBranchBridges;
    auto findAnnulus = [&](const Snapshot& snap,
                           std::vector<std::pair<int, int>>& pairs,
                           std::string& err) {
        const bool ok = charts.FindSurfaceAnnulusBands(snap, pairs, err, &discoveredBranchBridges);
        if (ok && (!pairs.empty() || !discoveredBranchBridges.empty()))
            foundAutoAnnulus = true;
        return ok;
    };
    auto findBranchBridges = [&](const Snapshot&,
                                 std::vector<RetopoBranchBridge>& bridges,
                                 std::string&) {
        bridges = discoveredBranchBridges;
        return true;
    };
    std::string buildError;
    meshingSnapshot_ = BuildRetopoGuideNetworkSnapshot(
        source,
        [&](auto endpoints, auto& paths, auto& error) {
            return charts.BuildSurfacePaths(endpoints, paths, error);
        },
        buildError,
        [&](auto& network, auto& error) {
            return charts.EmbedGuideNetwork(network, error);
        },
        RetopoTubeGuideMode::AutoLoft,
        {},
        findAnnulus,
        findBranchBridges);
    if (foundAutoAnnulus)
        hasTubeGuideBands_ = true;
    if (!buildError.empty())
        meshingSnapshotError_ = buildError;
    else if (!symmetryPreError.empty())
        meshingSnapshotError_ = symmetryPreError;

    if (symmetry_.enabled) {
        const int firstVirtualSegmentId = meshingSnapshot_.nextSegmentId;
        meshingSnapshot_ = BuildRetopoSymmetryMeshingSnapshot(
            meshingSnapshot_, symmetry_, SymmetryConstraintTolerance());
        ProjectSymmetryLineMeshingSnapshot(firstVirtualSegmentId);
        std::string seamError;
        if (!charts.AddSymmetryGuideSegments(
                meshingSnapshot_,
                symmetry_,
                SymmetryConstraintTolerance(),
                seamError,
                firstVirtualSegmentId) &&
            meshingSnapshotError_.empty()) {
            meshingSnapshotError_ = seamError;
        }
    }
    guides_.ApplyPatchOverrides(meshingSnapshot_.faces);
    meshingSnapshotValid_ = true;
}

MeshingGuideView RetopoTool::ActiveMeshingGuideView() {
    if (!meshingSnapshotValid_)
        return guides_.GetMeshingView();
    return {meshingSnapshot_.anchors, meshingSnapshot_.segments, meshingSnapshot_.faces};
}

SurfacePoint RetopoTool::ProjectSymmetryLineSurfacePoint(SurfacePoint point) const {
    const float lineTolerance = std::max(SymmetryMergeThreshold() * 2.0f, 1.0e-5f);
    if (std::fabs(RetopoSymmetrySignedCoordinate(symmetry_, point.world)) > lineTolerance)
        return point;

    point.world = ProjectToRetopoSymmetryPlane(symmetry_, point.world);

    const Vec3 planeNormal = RetopoSymmetryPlaneNormal(symmetry_);
    Vec3 projectionAxis = point.normal - planeNormal * point.normal.Dot(planeNormal);
    if (projectionAxis.LengthSq() <= 1.0e-12f)
        projectionAxis = point.normal;
    if (projectionAxis.LengthSq() <= 1.0e-12f)
        return point;

    SurfacePoint projected =
        projector_.ProjectWorldAlongNormalToSurface(point.world, projectionAxis, point);
    projected.world = ProjectToRetopoSymmetryPlane(symmetry_, projected.world);
    return projected;
}

void RetopoTool::ProjectSymmetryLineMeshingSnapshot(int firstVirtualSegmentId) {
    if (!symmetry_.enabled)
        return;

    for (Anchor& anchor : meshingSnapshot_.anchors)
        anchor.point = ProjectSymmetryLineSurfacePoint(anchor.point);

    auto anchorPoint = [&](int anchorId) -> std::optional<SurfacePoint> {
        if (const Anchor* anchor = FindAnchor(
                std::span<const Anchor>(meshingSnapshot_.anchors), anchorId)) {
            return anchor->point;
        }
        return std::nullopt;
    };

    for (Segment& segment : meshingSnapshot_.segments) {
        const std::optional<SurfacePoint> endpointA = anchorPoint(segment.anchorA);
        const std::optional<SurfacePoint> endpointB = anchorPoint(segment.anchorB);
        if (!endpointA || !endpointB)
            continue;

        const bool virtualSymmetrySegment =
            segment.id >= firstVirtualSegmentId &&
            std::fabs(RetopoSymmetrySignedCoordinate(symmetry_, endpointA->world)) <=
                SymmetryMergeThreshold() * 2.0f &&
            std::fabs(RetopoSymmetrySignedCoordinate(symmetry_, endpointB->world)) <=
                SymmetryMergeThreshold() * 2.0f;

        if (virtualSymmetrySegment && !segment.boundary && !endpointA->objectId.empty() &&
            endpointA->objectId == endpointB->objectId &&
            !projector_.IsExcludedSurface(endpointA->objectId)) {
            const Anchor* a = FindAnchor(
                std::span<const Anchor>(meshingSnapshot_.anchors), segment.anchorA);
            const Anchor* b = FindAnchor(
                std::span<const Anchor>(meshingSnapshot_.anchors), segment.anchorB);
            if (a && b && !a->boundary && !b->boundary) {
                segment.controls = {*endpointA, *endpointB};
                segment.renderPoints = {endpointA->world, endpointB->world};
                continue;
            }
        }

        if (virtualSymmetrySegment) {
            const float length = Distance(endpointA->world, endpointB->world);
            const float spacing = std::max(settings_.sampleSpacing, 0.001f);
            const int divisions = std::clamp(
                static_cast<int>(std::ceil(length / spacing)), 1, 128);
            segment.controls.clear();
            segment.renderPoints.clear();
            segment.controls.reserve(static_cast<size_t>(divisions) + 1u);
            segment.renderPoints.reserve(static_cast<size_t>(divisions) + 1u);
            for (int i = 0; i <= divisions; ++i) {
                const float t = static_cast<float>(i) / static_cast<float>(divisions);
                SurfacePoint point = LerpSurfacePoint(*endpointA, *endpointB, t);
                point.world = Lerp(endpointA->world, endpointB->world, t);
                point = ProjectSymmetryLineSurfacePoint(point);
                segment.controls.push_back(point);
                segment.renderPoints.push_back(point.world);
            }
            continue;
        }

        if (!segment.controls.empty()) {
            segment.controls.front() = *endpointA;
            segment.controls.back() = *endpointB;
        }
        if (!segment.renderPoints.empty()) {
            segment.renderPoints.front() = endpointA->world;
            segment.renderPoints.back() = endpointB->world;
        }
    }
}

void RetopoTool::EnsureMeshPreview(bool retainValidGeometry) {
    if ((gesture_ != Gesture::None && gesture_ != Gesture::AdjustDensity &&
         gesture_ != Gesture::DragPole) ||
        IsAwaitingLaunchDecision()) {
        return;
    }
    meshSettings_.depthBias = DepthBias();
    if (!meshPreview_.NeedsRebuild(meshSettings_)) {
        meshPreview_.Ensure({}, projector_, meshSettings_);
        return;
    }

    if (IsFieldGuidedMode()) {
        std::vector<std::string> refIds = definition_.referenceMeshIds;
        if (refIds.empty())
            refIds = projector_.ReferenceObjectIds();
        if (refIds.empty() && !symmetryReferenceId_.empty() &&
            symmetryReferenceId_ != activeOutputMeshId_) {
            refIds.push_back(symmetryReferenceId_);
        }
        if (refIds.empty()) {
            const Scene scene = GetRetopoHost().Scene();
            if (scene.Available()) {
                if (auto meshPaths = scene.ListPrimsOfType(nullptr, "mesh"); meshPaths) {
                    for (const std::string& id : meshPaths.Value()) {
                        if (id != activeOutputMeshId_ &&
                            scene.IsVisibleInHierarchy(nullptr, id.c_str()) &&
                            scene.IsPrimVisibleInIsolation(nullptr, id.c_str())) {
                            refIds.push_back(id);
                        }
                    }
                }
            }
        }
        RetopoMeshBuildResult fgResult = BuildFieldGuidedRetopoMesh(
            refIds, guides_.GetMeshingView(), meshSettings_, nullptr);
        meshPreview_.SetResult(std::move(fgResult), meshSettings_);
        return;
    }

    RetopoSurfaceProjector::PatchChartBatch charts(projector_);
    if (!meshingSnapshotValid_)
        RebuildMeshingSnapshot(charts);
    meshPreview_.Ensure(ActiveMeshingGuideView(),
                        projector_,
                        meshSettings_,
                        meshingSnapshotError_,
                        &charts,
                        retainValidGeometry || gesture_ == Gesture::AdjustDensity ||
                            gesture_ == Gesture::DragPole);
}

bool RetopoTool::BakeMeshPreview(const ToolHost* toolHost) {
    if (gesture_ != Gesture::None) {
        SetStatus(toolHost,
                  "Finish the Retopo gesture before baking a mesh.",
                  CLAY_SEVERITY_WARNING);
        return false;
    }
    EnsureMeshPreview();
    if (!meshPreview_.HasMesh() || meshPreview_.Result().unsupportedRegionCount > 0) {
        if (!meshPreview_.Status().empty())
            SetStatus(toolHost, meshPreview_.Status());
        return false;
    }

    RetopoMeshBuildResult bakeMesh = meshPreview_.Result();
    if (const std::shared_ptr<const RetopoMeshIndex> mesh = ActiveOutputMesh(false))
        ResolveRetopoBakeBindingsFromMesh(bakeMesh, *mesh);
    if (symmetry_.enabled && !IsFieldGuidedMode()) {
        std::string symmetryError;
        RetopoMeshBuildResult symmetricBakeMesh;
        if (!BuildSymmetricRetopoMeshResult(bakeMesh,
                                            symmetry_,
                                            SymmetryMergeThreshold(),
                                            symmetricBakeMesh,
                                            &symmetryError)) {
            SetStatus(toolHost,
                      symmetryError.empty() ? "Retopo symmetry bake failed." : symmetryError,
                      CLAY_SEVERITY_ERROR);
            return false;
        }
        bakeMesh = std::move(symmetricBakeMesh);
    }

    if (!PersistDefinition(toolHost))
        return false;

    Json args = MakeRetopoBakeMeshArgs(bakeMesh, "Retopo Mesh");
    if (!activeOutputMeshId_.empty())
        args["meshId"] = activeOutputMeshId_;
    if (!definitionId_.empty())
        args["definitionId"] = definitionId_;

    Json resultJson;
    std::string err;
    persistingDefinition_ = true;
    bool ok = false;
    if (toolHost && toolHost->Valid()) {
        std::string resStr;
        ok = toolHost->ExecuteCommandIndependentHistoryJson(
            "mesh.bakeRetopo", StringifyJson(args, false).c_str(), &resStr, &err);
        if (ok) {
            if (!resStr.empty() && ParseJson(resStr, resultJson)) {
            } else {
                resultJson = Json::Object();
            }
        }
    } else {
        ok = ExecuteHostCommand(toolHost, "mesh.bakeRetopo", args, &resultJson, &err);
    }
    persistingDefinition_ = false;
    if (!ok) {
        SetStatus(toolHost, err.empty() ? "Retopo bake failed." : err, CLAY_SEVERITY_WARNING);
        return false;
    }

    if (const Json* idVal = resultJson.Get("id"); idVal && idVal->IsString())
        activeOutputMeshId_ = idVal->AsString();
    activeOutputMeshStamp_ =
        activeOutputMeshId_.empty() ? RetopoMeshStamp{}
                                    : RetopoMeshCache::QueryStamp(activeOutputMeshId_);
    projector_.SetExcludedObjectId(activeOutputMeshId_);
    CaptureDefinitionWatch();

    Snapshot rebound = guides_.CaptureSnapshot();
    if (ResolveDefinitionBindings(rebound))
        guides_.RestoreSnapshot(rebound);
    UpdateActiveBoundaryConstraints();
    const bool savedBinding = PersistDefinition(toolHost);
    HideActiveOutputMeshForTool();
    bakedMeshOverlay_.MarkDirty();
    MarkMeshPreviewDirty();
    renderer_.MarkDirty();
    if (const Selection selection = GetRetopoHost().Selection()) {
        (void)selection.SetSelectedObjects({}, CLAY_SEL_OP_REPLACE, nullptr);
        (void)selection.ClearHover();
    }
    if (!savedBinding) {
        SetStatus(toolHost,
                  "Mesh baked. Its definition binding could not be saved; the owned mesh will be recovered when reopening.",
                  CLAY_SEVERITY_WARNING);
        return true;
    }
    SetStatus(toolHost, "Baked Retopo mesh; guides remain editable.");
    return true;
}

void RetopoTool::DoneTool(const ToolHost* toolHost) {
    if (toolHost && toolHost->Valid()) {
        (void)toolHost->ActivateTool("select");
        return;
    }
    const auto* toolsApi = GetRetopoHost().toolsApi;
    if (toolsApi && toolsApi->activate_tool)
        (void)toolsApi->activate_tool("select");
}

std::shared_ptr<const RetopoMeshIndex> RetopoTool::ActiveOutputMesh(bool acquireBvh) const {
    if (activeOutputMeshId_.empty())
        return nullptr;
    return GetRetopoMeshCache().Acquire(activeOutputMeshId_, nullptr, true, acquireBvh);
}

void RetopoTool::CaptureActiveOutputMeshFromSelection() {
    activeOutputMeshId_.clear();
    activeOutputMeshStamp_ = {};
    const Scene scene = GetRetopoHost().Scene();
    const Selection selection = GetRetopoHost().Selection();
    if (!scene.Available() || !selection)
        return;
    const std::string primary = selection.ActiveObject(nullptr);
    if (!primary.empty() && IsMeshPrimPath(scene, primary)) {
        activeOutputMeshId_ = primary;
        activeOutputMeshStamp_ = RetopoMeshCache::QueryStamp(primary);
        return;
    }
    const std::vector<std::string> selected = selection.SelectedObjects(nullptr);
    for (const std::string& id : selected) {
        if (IsMeshPrimPath(scene, id)) {
            activeOutputMeshId_ = id;
            activeOutputMeshStamp_ = RetopoMeshCache::QueryStamp(id);
            return;
        }
    }
}

void RetopoTool::HideActiveOutputMeshForTool() {
    if (activeOutputMeshId_.empty())
        return;
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available() || !IsMeshPrimPath(scene, activeOutputMeshId_))
        return;
    const bool visible = ReadPrimLocalVisibility(scene, activeOutputMeshId_);
    if (hiddenOutputMeshVisibility_.find(activeOutputMeshId_) == hiddenOutputMeshVisibility_.end())
        hiddenOutputMeshVisibility_[activeOutputMeshId_] = visible;
    if (visible)
        (void)scene.SetVisibility(nullptr, activeOutputMeshId_.c_str(), false);
    bakedMeshOverlay_.MarkDirty();
}

void RetopoTool::RestoreHiddenOutputMeshes() {
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available()) {
        hiddenOutputMeshVisibility_.clear();
        return;
    }
    for (const auto& [meshId, wasVisible] : hiddenOutputMeshVisibility_) {
        if (!IsMeshPrimPath(scene, meshId))
            continue;
        if (ReadPrimLocalVisibility(scene, meshId) != wasVisible)
            (void)scene.SetVisibility(nullptr, meshId.c_str(), wasVisible);
    }
    hiddenOutputMeshVisibility_.clear();
}

void RetopoTool::UpdateActiveBoundaryConstraints() {
    const std::shared_ptr<const RetopoMeshIndex> mesh =
        definition_.editMesh ? ActiveOutputMesh(false) : nullptr;
    if (!mesh || !mesh->IsValid()) {
        guides_.ClearBoundaryConstraints();
        MarkMeshPreviewDirty();
        renderer_.MarkDirty();
        return;
    }

    std::vector<BoundaryConstraint> constraints =
        ExtractBoundaryConstraints(*mesh, ReadRetopoBakedFaces(*mesh, definitionId_));
    constraints = FilterRetopoBoundaryConstraintsForSymmetry(
        constraints, symmetry_, SymmetryMergeThreshold());
    guides_.SetBoundaryConstraints(constraints);
    MarkMeshPreviewDirty();
    renderer_.MarkDirty();
}

void RetopoTool::RefreshActiveBoundaryConstraints() {
    guides_.Clear();
    renderer_.MarkDirty();
    UpdateActiveBoundaryConstraints();
}

float RetopoTool::SymmetryMergeThreshold() const {
    return std::max(settings_.sampleSpacing * 0.02f, 1.0e-5f);
}

float RetopoTool::SymmetryConstraintTolerance() const {
    return std::max(settings_.sampleSpacing * 0.35f, SymmetryMergeThreshold());
}

bool RetopoTool::ApplySymmetryConstraintsToGuides() {
    if (!symmetry_.enabled || definition_.editMesh)
        return false;
    Snapshot snapshot = guides_.CaptureSnapshot();
    if (!ApplyRetopoSymmetryConstraintToSnapshot(
            symmetry_, SymmetryConstraintTolerance(), snapshot)) {
        return false;
    }
    guides_.RestoreSnapshot(snapshot);
    guides_.RebuildAllSegments();
    return true;
}

void RetopoTool::CommitSymmetryConstraintEdit(const std::string& actionName,
                                              const ToolHost* toolHost) {
    if (!symmetry_.enabled)
        return;
    const Snapshot before = guides_.CaptureSnapshot();
    const bool changed = ApplySymmetryConstraintsToGuides();
    if (changed)
        CommitGuideEdit(before, true, actionName, toolHost);
}

void RetopoTool::BindSymmetryReference(std::string id) {
    symmetryReferenceId_ = std::move(id);
    symmetryRefIdentityRev_ = 0u;
    symmetryRefTransformRev_ = 0u;
    symmetryFrameBound_ = true;
    symmetryFrameValid_ = false;
    RefreshSymmetryFrame();
}

void RetopoTool::RefreshSymmetryFrame() {
    if (!symmetryFrameBound_)
        return;
    const Scene scene = GetRetopoHost().Scene();
    if (!scene.Available())
        return;

    Mat4 world;
    bool found = false;
    if (!symmetryReferenceId_.empty()) {
        if (auto rev = scene.GetPrimRevision(nullptr, symmetryReferenceId_.c_str());
            rev && rev.Value().isMesh) {
            found = true;
            if (symmetryFrameValid_ &&
                rev.Value().identity == symmetryRefIdentityRev_ &&
                rev.Value().worldTransform == symmetryRefTransformRev_) {
                return;
            }
            if (auto wm = scene.GetWorldMatrix(nullptr, symmetryReferenceId_.c_str(), true); wm)
                world = wm.Value();
            symmetryRefIdentityRev_ = rev.Value().identity;
            symmetryRefTransformRev_ = rev.Value().worldTransform;
            symmetryFrameValid_ = true;
        }
    }
    if (!found) {
        if (symmetryFrameValid_ && symmetryRefIdentityRev_ == 0u && symmetryRefTransformRev_ == 0u)
            return;
        symmetryRefIdentityRev_ = 0u;
        symmetryRefTransformRev_ = 0u;
        symmetryFrameValid_ = true;
    }

    symmetry_.localToWorld = world;
    symmetry_.worldToLocal = world.Inverse();
    MarkMeshPreviewDirty();
    renderer_.MarkDirty();
}

void RetopoTool::RefreshSymmetryGuideSurface(Vec2 screen) {
    RefreshSymmetryFrame();
    if (!symmetry_.enabled) {
        symmetryGuideObjectId_.clear();
        symmetryGuideSurfacePoint_.reset();
        return;
    }

    const std::optional<SurfacePoint> picked = projector_.PickSurface(screen);
    symmetryGuideObjectId_ = picked ? picked->objectId : std::string{};
    symmetryGuideSurfacePoint_ = picked;
    if (picked && symmetryReferenceId_.empty()) {
        BindSymmetryReference(picked->objectId);
        if (definitionId_.empty() && definition_.referenceMeshIds.empty())
            definition_.referenceMeshIds.push_back(picked->objectId);
    }
}

std::string RetopoTool::SymmetryGuideObjectId() const {
    if (!symmetryGuideObjectId_.empty())
        return symmetryGuideObjectId_;

    for (auto it = strokes_.Samples().rbegin(); it != strokes_.Samples().rend(); ++it) {
        if (!it->point.objectId.empty())
            return it->point.objectId;
    }
    for (const Anchor& anchor : guides_.Anchors()) {
        if (!anchor.point.objectId.empty())
            return anchor.point.objectId;
    }
    for (const Segment& segment : guides_.Segments()) {
        for (const SurfacePoint& point : segment.controls) {
            if (!point.objectId.empty())
                return point.objectId;
        }
    }
    return {};
}

std::optional<SurfacePoint> RetopoTool::SymmetryLinePreselectPoint(
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight) const {
    if (!symmetry_.enabled)
        return std::nullopt;

    std::optional<SurfacePoint> sourcePoint;
    const bool useSegmentHoverPoint = hover_.hasSegmentHit && !hover_.segmentLine;
    if (useSegmentHoverPoint) {
        SurfacePoint point;
        point.world = hover_.segmentHit.world;
        point.hasNormal = false;
        if (const Segment* segment = guides_.FindSegment(hover_.segmentHit.segmentId)) {
            point = SampleSegmentRenderPoint(*segment, hover_.segmentHit.segmentT);
            point.world = hover_.segmentHit.world;
        }
        sourcePoint = point;
    } else {
        sourcePoint = symmetryGuideSurfacePoint_;
    }

    if (!sourcePoint)
        return std::nullopt;
    if (gesture_ != Gesture::None && !useSegmentHoverPoint)
        return std::nullopt;

    const Scene scene = GetRetopoHost().Scene();
    SurfacePoint point = *sourcePoint;
    if (!point.objectId.empty() && scene.Available() &&
        !scene.IsVisibleInHierarchy(nullptr, point.objectId.c_str())) {
        return std::nullopt;
    }

    StrokeSample sample;
    sample.point = point;
    const float tolerance = RetopoSymmetryWorldSnapTolerance(
        camera, sample.point.world, viewportHeight, settings_.snapPixels, settings_.sampleSpacing);
    ConstrainStrokeSampleToRetopoSymmetry(
        symmetry_, tolerance, camera, viewportWidth, viewportHeight, sample);
    if (!sample.symmetryLine)
        return std::nullopt;
    return sample.point;
}

void RetopoTool::BuildSymmetrySurfaceGuide(const OverlayDrawer& drawer,
                                           float clipDepthBias) const {
    if (!symmetry_.enabled)
        return;

    const std::string objectId = SymmetryGuideObjectId();
    const Scene scene = GetRetopoHost().Scene();
    if (objectId.empty() || !scene.Available() ||
        !scene.IsVisibleInHierarchy(nullptr, objectId.c_str())) {
        return;
    }

    const std::shared_ptr<const RetopoMeshIndex> mesh =
        GetRetopoMeshCache().Acquire(objectId, nullptr, true, false);
    if (!mesh || !mesh->IsValid())
        return;

    const RetopoMeshStamp meshStamp = mesh->Stamp();
    if (!symmetryContourCache_.valid ||
        symmetryContourCache_.objectId != objectId ||
        symmetryContourCache_.meshStamp != meshStamp ||
        symmetryContourCache_.axis != symmetry_.axis ||
        std::memcmp(symmetryContourCache_.localToWorld.m,
                    symmetry_.localToWorld.m,
                    sizeof(symmetry_.localToWorld.m)) != 0) {
        symmetryContourCache_.lineVerts.clear();
        symmetryContourCache_.lineColors.clear();
        const float planeEpsilon = std::max(projector_.DefaultWorldSpacing() * 0.005f, 1.0e-6f);
        BoundingBox3 worldBounds = mesh->WorldBounds();
        if (auto clayBounds = scene.GetBounds(nullptr, objectId.c_str(), true, false); clayBounds)
            worldBounds = clayBounds.Value();
        AppendMeshSymmetryContour(*mesh,
                                  symmetry_,
                                  worldBounds,
                                  planeEpsilon,
                                  symmetryContourCache_.lineVerts,
                                  symmetryContourCache_.lineColors);
        symmetryContourCache_.objectId = objectId;
        symmetryContourCache_.meshStamp = meshStamp;
        symmetryContourCache_.localToWorld = symmetry_.localToWorld;
        symmetryContourCache_.axis = symmetry_.axis;
        symmetryContourCache_.valid = true;
    }

    if (symmetryContourCache_.lineVerts.empty())
        return;

    ModelingToolPreview::SubmitColoredLines(drawer,
                                            kRetopoSymmetryChannel,
                                            symmetryContourCache_.lineVerts,
                                            symmetryContourCache_.lineColors,
                                            3.0f,
                                            "retopo",
                                            clipDepthBias);
}

void RetopoTool::BuildDensitySliderOverlay(const ClayViewportCamera& view,
                                           const OverlayDrawer& drawer) const {
    if (selectedGuideIds_.empty() || densityViewportPickId_ == 0u ||
        view.viewport_id != densityViewportPickId_ ||
        view.viewport_width < 160 || view.viewport_height < 120 ||
        (gesture_ != Gesture::None && gesture_ != Gesture::AdjustDensity)) {
        return;
    }

    const float vw = static_cast<float>(view.viewport_width);
    const float vh = static_cast<float>(view.viewport_height);
    const float width = std::min(320.0f, vw - 32.0f);
    const float x = (vw - width) * 0.5f;
    const float y = vh - 108.0f;
    const float start = x + 24.0f;
    const float end = x + width - 24.0f;
    const float trackY = y + 58.0f;

    const std::array<ClayVec2, 4> panelPts{{
        {x, y}, {x + width, y}, {x + width, y + 84.0f}, {x, y + 84.0f},
    }};
    const Color4 bgCol = ToColor4(kDensityPanelBg);
    const std::array<ClayOverlayTriangleVertex, 6> fill{{
        {{panelPts[0].x, panelPts[0].y, 0.0f}, {0.0f, 0.0f, 1.0f}, bgCol},
        {{panelPts[1].x, panelPts[1].y, 0.0f}, {0.0f, 0.0f, 1.0f}, bgCol},
        {{panelPts[2].x, panelPts[2].y, 0.0f}, {0.0f, 0.0f, 1.0f}, bgCol},
        {{panelPts[0].x, panelPts[0].y, 0.0f}, {0.0f, 0.0f, 1.0f}, bgCol},
        {{panelPts[2].x, panelPts[2].y, 0.0f}, {0.0f, 0.0f, 1.0f}, bgCol},
        {{panelPts[3].x, panelPts[3].y, 0.0f}, {0.0f, 0.0f, 1.0f}, bgCol},
    }};
    drawer.Triangles(kRetopoDensityChannel, fill, false, 0.0f, "retopo");

    const Color4 borderCol = ToColor4(kDensityBorder);
    for (size_t i = 0; i < panelPts.size(); ++i) {
        const ClayVec2 a = panelPts[i];
        const ClayVec2 b = panelPts[(i + 1u) % 4u];
        drawer.Line(kRetopoDensityChannel, {a.x, a.y, 0.0f}, {b.x, b.y, 0.0f},
                    borderCol, 1.0f, "retopo");
    }

    const std::string label =
        "Density " + std::to_string(static_cast<int>(std::round(densityFactor_ * 100.0f))) +
        "% (" + std::to_string(selectedGuideIds_.size()) + " curves)";
    drawer.Text(kRetopoDensityChannel,
                {start, y + 13.0f, 0.0f},
                label,
                ToColor4(kDensityText),
                18.0f,
                true,
                false,
                "retopo");

    drawer.Line(kRetopoDensityChannel,
                {start, trackY, 0.0f},
                {end, trackY, 0.0f},
                ToColor4(kDensityTrack),
                4.0f,
                "retopo");
    const float t = std::clamp(std::log2(densityFactor_) / 6.0f + 0.5f, 0.0f, 1.0f);
    const float knob = start + (end - start) * t;
    const Color4 selCol = ToColor4(kDensitySelected);
    drawer.Line(kRetopoDensityChannel,
                {start, trackY, 0.0f},
                {knob, trackY, 0.0f},
                selCol,
                4.0f,
                "retopo");
    drawer.Point(kRetopoDensityChannel,
                 {knob, trackY, 0.0f},
                 selCol,
                 16.0f,
                 CLAY_OVERLAY_POINT_CIRCLE,
                 "retopo");

    const std::array<ClayVec2, 4> trackPts{{
        {start - 8.0f, trackY - 12.0f},
        {end + 8.0f, trackY - 12.0f},
        {end + 8.0f, trackY + 12.0f},
        {start - 8.0f, trackY + 12.0f},
    }};
    ClayInteractionRegion panelRegion{};
    panelRegion.struct_size = sizeof(ClayInteractionRegion);
    panelRegion.shape = CLAY_INTERACTION_SHAPE_POLYGON;
    panelRegion.capabilities = CLAY_OVERLAY_CAP_MANIPULATE | CLAY_OVERLAY_CAP_HOVER;
    panelRegion.points = panelPts.data();
    panelRegion.point_count = static_cast<uint32_t>(panelPts.size());
    panelRegion.owner_id = "retopo";
    panelRegion.sub_id = "retopo-density:panel";
    panelRegion.label = "Selected Curve Density";
    panelRegion.sort_point = {x + width * 0.5f, trackY};
    panelRegion.priority = 10000;

    ClayInteractionRegion sliderRegion = panelRegion;
    sliderRegion.points = trackPts.data();
    sliderRegion.point_count = static_cast<uint32_t>(trackPts.size());
    sliderRegion.sub_id = "retopo-density:slider";
    sliderRegion.priority = 10001;
    sliderRegion.hit_point = {start, end, trackY};

    const std::array<ClayInteractionRegion, 2> regions{panelRegion, sliderRegion};
    drawer.SubmitInteractionRegions(kRetopoDensityChannel, regions);
}

void RetopoTool::BuildGuideMarqueeOverlay(const ClayViewportCamera& view,
                                          const OverlayDrawer& drawer) const {
    if (gesture_ != Gesture::MarqueeGuides || !marqueeGesture_.moved ||
        marqueeViewportPickId_ == 0u || view.viewport_id != marqueeViewportPickId_) {
        return;
    }

    const Vec2 a = marqueeGesture_.startLocal;
    const Vec2 b = marqueeGesture_.currentLocal;
    const float x0 = std::min(a.x, b.x);
    const float y0 = std::min(a.y, b.y);
    const float x1 = std::max(a.x, b.x);
    const float y1 = std::max(a.y, b.y);

    const std::array<ClayVec3, 4> corners{{
        {x0, y0, 0.0f}, {x1, y0, 0.0f}, {x1, y1, 0.0f}, {x0, y1, 0.0f},
    }};
    const Color4 fillCol = ToColor4({255, 255, 255, 40});
    const std::array<ClayOverlayTriangleVertex, 6> fill{{
        {corners[0], {0.0f, 0.0f, 1.0f}, fillCol},
        {corners[1], {0.0f, 0.0f, 1.0f}, fillCol},
        {corners[2], {0.0f, 0.0f, 1.0f}, fillCol},
        {corners[0], {0.0f, 0.0f, 1.0f}, fillCol},
        {corners[2], {0.0f, 0.0f, 1.0f}, fillCol},
        {corners[3], {0.0f, 0.0f, 1.0f}, fillCol},
    }};
    drawer.Triangles(kRetopoMarqueeChannel, fill, false, 0.0f, "retopo");

    const Color4 lineCol = ToColor4({255, 255, 255, 180});
    for (size_t i = 0; i < 4u; ++i)
        drawer.Line(kRetopoMarqueeChannel, Vec3(corners[i]), Vec3(corners[(i + 1u) % 4u]), lineCol, 1.0f, "retopo");
}

void RetopoTool::UpdateSlicePreview(Vec2 screen, Vec2 local, const ViewportState& state) {
    if (!sliceGesture_.moved || !state.valid) {
        slicePreviewLoops_.clear();
        return;
    }
    if (Distance(local, lastSlicePreviewLocal_) < 2.0f && !slicePreviewLoops_.empty())
        return;
    lastSlicePreviewLocal_ = local;

    RetopoSliceOptions options;
    options.excludedObjectId = activeOutputMeshId_;
    options.referenceObjectIds = definition_.referenceMeshIds;
    options.frontmostOnly = sliceFrontmostOnly_;
    options.visibilityProjector = &projector_;
    slicePreviewLoops_ = BuildRetopoSliceLoops(
        state.view,
        sliceGesture_.startScreen,
        screen,
        sliceGesture_.startLocal,
        local,
        state.camera,
        state.width,
        state.height,
        settings_,
        options);
}

void RetopoTool::BuildSliceGestureOverlay(const OverlayDrawer& drawer,
                                          float clipDepthBias) const {
    if (gesture_ != Gesture::SliceThroughMesh)
        return;

    const Vec2 start = sliceGesture_.startLocal;
    const Vec2 end = sliceGesture_.currentLocal;
    const float dx = end.x - start.x;
    const float dy = end.y - start.y;
    if (dx * dx + dy * dy <= 1.0f)
        return;

    const bool sliceSoftFlow = IsFieldGuidedMode() && !activeStrokeHardEdge_;
    const ColorRGBA8 frontColor = sliceSoftFlow ? kFlowGuideColor : kSlicePreviewFrontColor;
    const ColorRGBA8 backColor = sliceSoftFlow
        ? ColorRGBA8{kFlowGuideColor.r, kFlowGuideColor.g, kFlowGuideColor.b, 95}
        : kSlicePreviewBackColor;

    drawer.Line(kRetopoSliceOverlayChannel,
                {start.x, start.y, 0.0f},
                {end.x, end.y, 0.0f},
                ToColor4(frontColor),
                2.5f,
                "retopo");

    if (!slicePreviewLoops_.empty()) {
        std::vector<Vec3> ringVerts;
        std::vector<ColorRGBA8> frontColors;
        std::vector<ColorRGBA8> backColors;
        for (const auto& loop : slicePreviewLoops_) {
            for (const SliceGuideSegment& seg : BuildSliceGuideSegments(loop)) {
                if (seg.controls.size() < 2u)
                    continue;
                for (size_t i = 0; i + 1u < seg.controls.size(); ++i) {
                    ringVerts.push_back(seg.controls[i].world);
                    ringVerts.push_back(seg.controls[i + 1u].world);
                    frontColors.push_back(frontColor);
                    frontColors.push_back(frontColor);
                    backColors.push_back(backColor);
                    backColors.push_back(backColor);
                }
            }
        }
        if (!ringVerts.empty()) {
            ModelingToolPreview::SubmitColoredLines(drawer,
                                                    kRetopoSuppressedPatchMarkerChannel,
                                                    ringVerts,
                                                    backColors,
                                                    2.0f,
                                                    "retopo",
                                                    clipDepthBias);
            ModelingToolPreview::SubmitColoredLines(drawer,
                                                    kRetopoGuidesChannel,
                                                    ringVerts,
                                                    frontColors,
                                                    3.5f,
                                                    "retopo",
                                                    clipDepthBias);
        }
    }
}

std::vector<RetopoTool::SliceGuideSegment> RetopoTool::BuildSliceGuideSegments(
    const std::vector<SurfacePoint>& controls) const {
    std::vector<SliceGuideSegment> result;
    if (controls.size() < 4u)
        return result;

    auto appendUniqueControl = [&](std::vector<SurfacePoint>& span, SurfacePoint point) {
        const float minDistance = kMinSegmentLength;
        if (!span.empty() && DistanceSq(span.back().world, point.world) <= minDistance * minDistance) {
            span.back() = point;
            return;
        }
        span.push_back(std::move(point));
    };

    auto appendClosedCopy = [&] {
        SliceGuideSegment segment;
        segment.closed = true;
        segment.fromClosedLoop = true;
        segment.controls = controls;
        if (!segment.controls.empty() &&
            Distance(segment.controls.front().world, segment.controls.back().world) > kMinSegmentLength) {
            segment.controls.push_back(segment.controls.front());
        }
        result.push_back(std::move(segment));
    };

    if (!symmetry_.enabled) {
        appendClosedCopy();
        return result;
    }

    std::vector<SurfacePoint> ring = controls;
    if (Distance(ring.front().world, ring.back().world) <= kMinSegmentLength)
        ring.pop_back();
    if (ring.size() < 3u)
        return result;

    const float lineTolerance = std::max(SymmetryMergeThreshold() * 2.0f, 1.0e-5f);
    std::vector<float> signedCoordinates;
    signedCoordinates.reserve(ring.size());
    int firstDisallowed = -1;
    for (size_t i = 0; i < ring.size(); ++i) {
        const float signedCoordinate = RetopoSymmetrySignedCoordinate(symmetry_, ring[i].world);
        signedCoordinates.push_back(signedCoordinate);
        if (firstDisallowed < 0 && signedCoordinate < -lineTolerance)
            firstDisallowed = static_cast<int>(i);
    }

    if (firstDisallowed < 0) {
        appendClosedCopy();
        return result;
    }

    auto snapLinePoint = [&](SurfacePoint point) {
        point.world = ProjectToRetopoSymmetryPlane(symmetry_, point.world);
        return ProjectSymmetryLineSurfacePoint(point);
    };

    auto constrainedAllowedPoint = [&](SurfacePoint point, float signedCoordinate) {
        if (std::fabs(signedCoordinate) <= lineTolerance)
            return snapLinePoint(point);
        return point;
    };

    auto crossingPoint = [&](const SurfacePoint& a,
                             const SurfacePoint& b,
                             float signedA,
                             float signedB) {
        const float denominator = signedA - signedB;
        const float t = std::fabs(denominator) > 1.0e-12f
            ? std::clamp(signedA / denominator, 0.0f, 1.0f)
            : 0.5f;
        return snapLinePoint(LerpSurfacePoint(a, b, t));
    };

    auto finishSpan = [&](std::vector<SurfacePoint>& span) {
        if (span.size() < 2u ||
            Distance(span.front().world, span.back().world) <= kMinSegmentLength) {
            span.clear();
            return;
        }
        SliceGuideSegment segment;
        segment.controls = std::move(span);
        segment.closed = false;
        segment.fromClosedLoop = true;
        result.push_back(std::move(segment));
        span.clear();
    };

    std::vector<SurfacePoint> currentSpan;
    bool inSpan = false;
    const size_t count = ring.size();
    for (size_t step = 0; step < count; ++step) {
        const size_t i = (static_cast<size_t>(firstDisallowed) + step) % count;
        const size_t next = (i + 1u) % count;
        const float signedA = signedCoordinates[i];
        const float signedB = signedCoordinates[next];
        const bool allowedA = signedA >= -lineTolerance;
        const bool allowedB = signedB >= -lineTolerance;

        if (allowedA) {
            if (!inSpan) {
                currentSpan.clear();
                inSpan = true;
            }
            appendUniqueControl(currentSpan, constrainedAllowedPoint(ring[i], signedA));
        }

        if (allowedA == allowedB)
            continue;

        if (!inSpan) {
            currentSpan.clear();
            inSpan = true;
        }
        appendUniqueControl(currentSpan, crossingPoint(ring[i], ring[next], signedA, signedB));

        if (allowedA && !allowedB) {
            finishSpan(currentSpan);
            inSpan = false;
        }
    }

    if (inSpan)
        finishSpan(currentSpan);
    return result;
}

int RetopoTool::AddSliceGuideSegment(SliceGuideSegment segment, int explicitLoopId) {
    if (segment.controls.size() < 2u)
        return -1;

    auto ensureAnchor = [&](const SurfacePoint& point) {
        StrokeSample sample;
        sample.point = point;
        sample.symmetryLine =
            symmetry_.enabled &&
            std::fabs(RetopoSymmetrySignedCoordinate(symmetry_, point.world)) <=
                std::max(SymmetryMergeThreshold() * 2.0f, 1.0e-5f);
        return guides_.EnsureAnchorForSample(sample, true, false);
    };

    const int anchorA = ensureAnchor(segment.controls.front());
    const int anchorB = segment.closed ? anchorA : ensureAnchor(segment.controls.back());
    if (anchorA < 0 || anchorB < 0)
        return -1;

    if (segment.closed &&
        Distance(segment.controls.front().world, segment.controls.back().world) > kMinSegmentLength) {
        segment.controls.push_back(segment.controls.front());
    }

    const int id = guides_.AddSegment(
        anchorA, anchorB, std::move(segment.controls), false, {}, 0.0f, 1.0f, true);
    if (id >= 0) {
        if (Segment* added = guides_.FindSegment(id)) {
            if (explicitLoopId > 0)
                added->loopId = explicitLoopId;
            else if (segment.fromClosedLoop && added->loopId == 0)
                added->loopId = id;
            if (IsFieldGuidedMode())
                added->hardEdge = activeStrokeHardEdge_;
        }
    }
    return id;
}

bool RetopoTool::FinishDrawStroke(Vec2 screen,
                                  Vec2 local,
                                  const CameraState& camera,
                                  int viewportWidth,
                                  int viewportHeight,
                                  const ToolHost& toolHost) {
    Snapshot before = guides_.CaptureSnapshot();
    if (strokes_.TryInsertAnchorFromClick(local, guides_)) {
        CommitGuideEdit(before,
                        !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                        "Insert Retopo Anchor",
                        &toolHost);
        ClearGesture();
        return true;
    }

    const bool fieldMode = IsFieldGuidedMode();
    const bool allowSnap = !fieldMode || activeStrokeHardEdge_;
    strokes_.AppendSample(screen,
                          allowSnap,
                          true,
                          guides_,
                          projector_,
                          picker_,
                          camera,
                          viewportWidth,
                          viewportHeight,
                          (!fieldMode && symmetry_.enabled) ? &symmetry_ : nullptr);
    before = guides_.CaptureSnapshot();
    std::set<int> previousSegmentIds;
    if (fieldMode) {
        for (const Segment& seg : before.segments)
            previousSegmentIds.insert(seg.id);
    }
    if (!strokes_.Finalize(guides_, projector_, camera, viewportWidth, viewportHeight)) {
        guides_.RestoreSnapshot(before);
        SetStatus(&toolHost,
                  "Retopo guide could not attach: increase the boundary's divisions or reset it to Auto.",
                  CLAY_SEVERITY_WARNING);
        ClearGesture();
        return true;
    }
    if (fieldMode) {
        Snapshot tagged = guides_.CaptureSnapshot();
        for (Segment& seg : tagged.segments) {
            if (!previousSegmentIds.contains(seg.id))
                seg.hardEdge = activeStrokeHardEdge_;
        }
        guides_.RestoreSnapshot(tagged);
    } else {
        ApplySymmetryConstraintsToGuides();
    }
    const std::string actionLabel = fieldMode
        ? (activeStrokeHardEdge_ ? "Draw Retopo Hard Edge" : "Draw Retopo Flow Guide")
        : "Draw Retopo Curve";
    CommitGuideEdit(before,
                    !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                    actionLabel,
                    &toolHost);
    ClearGesture();
    return true;
}

bool RetopoTool::FinishSliceThroughMesh(Vec2 screen,
                                        Vec2 local,
                                        const ViewportState& state,
                                        const ToolHost& toolHost) {
    sliceGesture_.Update(screen, local, kRetopoSliceMinDragPixels);
    if (!sliceGesture_.moved || !state.valid) {
        ClearGesture();
        return true;
    }

    RetopoSliceOptions sliceOptions;
    sliceOptions.excludedObjectId = activeOutputMeshId_;
    sliceOptions.referenceObjectIds = definition_.referenceMeshIds;
    sliceOptions.frontmostOnly = sliceFrontmostOnly_;
    sliceOptions.visibilityProjector = &projector_;
    std::vector<std::vector<SurfacePoint>> loops = BuildRetopoSliceLoops(
        state.view,
        sliceGesture_.startScreen,
        screen,
        sliceGesture_.startLocal,
        local,
        state.camera,
        state.width,
        state.height,
        settings_,
        sliceOptions);
    if (loops.empty()) {
        SetStatus(&toolHost, "Retopo slice did not find a closed visible mesh section.");
        ClearGesture();
        return true;
    }

    Snapshot before = guides_.CaptureSnapshot();
    const bool hadExistingSegments = guides_.HasUserCurves();

    bool addedSegment = false;
    size_t addedLoops = 0u;
    for (const auto& controls : loops) {
        bool addedLoop = false;
        int sharedLoopId = 0;
        for (SliceGuideSegment& segment : BuildSliceGuideSegments(controls)) {
            const int id = AddSliceGuideSegment(std::move(segment), sharedLoopId);
            if (id >= 0) {
                if (sharedLoopId == 0)
                    sharedLoopId = id;
                addedLoop = true;
            }
        }
        if (addedLoop)
            ++addedLoops;
        addedSegment = addedLoop || addedSegment;
    }

    if (!addedSegment) {
        guides_.RestoreSnapshot(before);
        SetStatus(&toolHost, "Retopo slice could not create a guide segment.");
        ClearGesture();
        return true;
    }

    if (hadExistingSegments && !IsFieldGuidedMode()) {
        Snapshot snapped = guides_.CaptureSnapshot();
        std::string splitError;
        if (SplitRetopoNetworkIntersections(snapped, splitError) && splitError.empty()) {
            guides_.RestoreSnapshot(snapped);
            guides_.RebuildAllSegments();
        }
    }

    const bool changed = !guides_.SnapshotEquals(before, guides_.CaptureSnapshot());
    const std::string actionLabel = IsFieldGuidedMode()
        ? (activeStrokeHardEdge_ ? "Slice Retopo Hard Edge Loops" : "Slice Retopo Flow Loops")
        : "Slice Retopo Loops";
    CommitGuideEdit(before, changed, actionLabel, &toolHost);
    if (changed) {
        const char* singular = IsFieldGuidedMode()
            ? (activeStrokeHardEdge_ ? " hard edge loop." : " flow guide loop.")
            : " flow loop.";
        const char* plural = IsFieldGuidedMode()
            ? (activeStrokeHardEdge_ ? " hard edge loops." : " flow guide loops.")
            : " flow loops.";
        SetStatus(&toolHost,
                  "Retopo: sliced " + std::to_string(addedLoops) +
                      (addedLoops == 1u ? singular : plural));
    }
    ClearGesture();
    return true;
}

int RetopoTool::ActiveSelectedLoopId() const {
    if (selectedGuideIds_.empty())
        return 0;
    int commonLoopId = 0;
    for (int id : selectedGuideIds_) {
        const Segment* seg = guides_.FindSegment(id);
        if (!seg || seg->boundary)
            return 0;
        const int lid = seg->loopId > 0 ? seg->loopId : (seg->closed ? seg->id : 0);
        if (lid <= 0)
            return 0;
        if (commonLoopId == 0)
            commonLoopId = lid;
        else if (commonLoopId != lid)
            return 0;
    }
    return commonLoopId;
}

int RetopoTool::ResolveTargetLoopId() const {
    if (const int selectedLoop = ActiveSelectedLoopId(); selectedLoop > 0)
        return selectedLoop;
    if (hover_.segmentId >= 0) {
        if (const Segment* seg = guides_.FindSegment(hover_.segmentId); seg && !seg->boundary)
            return seg->loopId > 0 ? seg->loopId : (seg->closed ? seg->id : 0);
    }
    return 0;
}

void RetopoTool::SelectWholeLoop(int loopId, bool additive) {
    const std::vector<int> segs = guides_.SegmentIdsForLoop(loopId);
    if (segs.empty())
        return;
    densityBaselineCounts_.clear();
    densityFactor_ = 1.0f;
    densityViewportPickId_ = hasLastViewport_ ? lastViewport_.viewport_id : 0u;
    if (!additive)
        selectedGuideIds_.clear();
    selectedGuideIds_.insert(selectedGuideIds_.end(), segs.begin(), segs.end());
    std::sort(selectedGuideIds_.begin(), selectedGuideIds_.end());
    selectedGuideIds_.erase(
        std::unique(selectedGuideIds_.begin(), selectedGuideIds_.end()),
        selectedGuideIds_.end());
    renderer_.MarkDirty();
}

std::vector<RetopoMeshPole> RetopoTool::InteractableMeshPoles() const {
    if (IsFieldGuidedMode())
        return {};
    const auto& rawPoles = meshPreview_.Result().poles;
    if (rawPoles.empty())
        return {};
    const auto& authoredFaces = guides_.Faces();
    if (authoredFaces.empty())
        return {};

    std::set<std::vector<int>> authoredCycles;
    for (const PatchFace& f : authoredFaces) {
        if (!f.suppressed && !f.anchors.empty())
            authoredCycles.insert(CanonicalRetopoCycle(f.anchors));
    }
    if (authoredCycles.empty())
        return {};

    const auto& activeFaces = meshingSnapshotValid_ ? meshingSnapshot_.faces : authoredFaces;
    auto isAuthoredPatch = [&](int patchId) -> bool {
        if (patchId < 0)
            return false;
        for (const PatchFace& f : activeFaces) {
            if (f.id == patchId) {
                return !f.suppressed && !f.anchors.empty() &&
                       authoredCycles.contains(CanonicalRetopoCycle(f.anchors));
            }
        }
        return false;
    };

    std::map<int, RetopoMeshPole> primaryByPatch;
    for (const RetopoMeshPole& pole : rawPoles) {
        if (!pole.draggable || !isAuthoredPatch(pole.patchId))
            continue;
        auto it = primaryByPatch.find(pole.patchId);
        if (it == primaryByPatch.end()) {
            primaryByPatch.emplace(pole.patchId, pole);
        } else {
            const int oldScore =
                it->second.valence >= 5 ? (100 + it->second.valence) : (50 - it->second.valence);
            const int newScore =
                pole.valence >= 5 ? (100 + pole.valence) : (50 - pole.valence);
            if (newScore > oldScore)
                it->second = pole;
        }
    }

    std::vector<RetopoMeshPole> out;
    out.reserve(primaryByPatch.size());
    for (auto& [patchId, pole] : primaryByPatch) {
        (void)patchId;
        out.push_back(std::move(pole));
    }
    return out;
}

std::optional<RetopoMeshPole> RetopoTool::PickMeshPole(Vec2 local,
                                                       const CameraState& camera,
                                                       int viewportWidth,
                                                       int viewportHeight) const {
    const std::vector<RetopoMeshPole> poles = InteractableMeshPoles();
    if (poles.empty())
        return std::nullopt;
    SelectionProjector selProj(camera, viewportWidth, viewportHeight);
    constexpr float kPolePickPixels = 16.0f;
    float bestDist = kPolePickPixels;
    std::optional<RetopoMeshPole> best;
    for (const RetopoMeshPole& pole : poles) {
        if (!pole.draggable || pole.patchId < 0)
            continue;
        if (!selProj.IsInFront(pole.world))
            continue;
        const Vec2 screen = selProj.ToScreen(pole.world);
        const float dist = Distance(screen, local);
        if (dist > bestDist)
            continue;
        if (!projector_.IsWorldPointVisible(pole.world, camera, nullptr, 8.0f))
            continue;
        bestDist = dist;
        best = pole;
    }
    return best;
}

bool RetopoTool::BeginPoleDrag(const RetopoMeshPole& pole, Vec2) {
    const PatchFace* face = FindActivePatchFace(pole.patchId);
    if (!face || face->anchors.empty())
        return false;
    poleDragPatchId_ = pole.patchId;
    poleDragAnchorCycle_ = face->anchors;
    poleDragBefore_ = guides_.CaptureSnapshot();
    poleDragChanged_ = false;
    gesture_ = Gesture::DragPole;
    return true;
}

void RetopoTool::UpdatePoleDrag(Vec2 screen, Vec2) {
    if (gesture_ != Gesture::DragPole || poleDragAnchorCycle_.empty())
        return;
    const std::optional<SurfacePoint> picked = projector_.PickSurface(screen);
    if (!picked)
        return;
    Vec3 target = picked->world;
    if (symmetry_.enabled)
        ConstrainPointToRetopoSymmetry(symmetry_, SymmetryConstraintTolerance(), target);
    if (guides_.SetPatchPoleTargetByAnchorCycle(poleDragAnchorCycle_, target)) {
        poleDragChanged_ = true;
        if (meshingSnapshotValid_)
            guides_.ApplyPatchOverrides(meshingSnapshot_.faces);
        meshPreview_.MarkDirty();
        renderer_.MarkDirty();
    }
}

void RetopoTool::FinishPoleDrag(Vec2 screen, Vec2 local, const ToolHost& toolHost) {
    UpdatePoleDrag(screen, local);
    if (!poleDragBefore_) {
        ClearGesture();
        return;
    }
    Snapshot before = std::move(*poleDragBefore_);
    poleDragBefore_.reset();
    const bool changed = poleDragChanged_ &&
        !guides_.SnapshotEquals(before, guides_.CaptureSnapshot());
    ClearGesture();
    if (changed) {
        CommitGuideEdit(before, true, "Move Retopo Pole Target", &toolHost);
        SetStatus(&toolHost, "Retopo: updated soft pole target (Ctrl+click pole to reset).");
    }
}

bool RetopoTool::BeginOffsetLoop(int loopId, Vec2 startLocal, const ToolHost* toolHost) {
    const std::vector<int> segIds = guides_.SegmentIdsForLoop(loopId);
    if (segIds.empty())
        return false;

    std::map<int, std::vector<const Segment*>> adj;
    for (int id : segIds) {
        const Segment* s = guides_.FindSegment(id);
        if (!s || s->renderPoints.size() < 2u)
            continue;
        adj[s->anchorA].push_back(s);
        adj[s->anchorB].push_back(s);
    }
    if (adj.empty())
        return false;

    int startAnchor = adj.begin()->first;
    bool isClosed = true;
    for (const auto& [anchor, inc] : adj) {
        if (inc.size() == 1u) {
            startAnchor = anchor;
            isClosed = false;
            break;
        }
    }

    std::vector<SurfacePoint> ordered;
    int at = startAnchor;
    int prevSeg = -1;
    std::set<int> usedSegs;
    while (usedSegs.size() < segIds.size()) {
        const Segment* next = nullptr;
        for (const Segment* cand : adj[at]) {
            if (cand->id != prevSeg && !usedSegs.contains(cand->id)) {
                next = cand;
                break;
            }
        }
        if (!next)
            break;
        usedSegs.insert(next->id);
        const bool forward = next->anchorA == at;
        const float len = PolylineLength(next->renderPoints);
        float dist = 0.0f;
        std::vector<SurfacePoint> span;
        span.reserve(next->renderPoints.size());
        for (size_t i = 0; i < next->renderPoints.size(); ++i) {
            if (i)
                dist += Distance(next->renderPoints[i - 1u], next->renderPoints[i]);
            SurfacePoint pt = SampleSurfaceControlFrame(
                next->controls, len > 0.0f ? dist / len : 0.0f);
            pt.world = next->renderPoints[i];
            span.push_back(std::move(pt));
        }
        if (!forward)
            std::reverse(span.begin(), span.end());
        for (size_t i = 0; i < span.size(); ++i) {
            if (!ordered.empty() && i == 0u)
                continue;
            ordered.push_back(std::move(span[i]));
        }
        prevSeg = next->id;
        at = forward ? next->anchorB : next->anchorA;
    }

    if (isClosed && ordered.size() >= 2u &&
        Distance(ordered.front().world, ordered.back().world) <= kMinSegmentLength * 10.0f) {
        ordered.pop_back();
    }
    if (ordered.size() < 3u)
        return false;

    const size_t targetSamples = std::clamp<size_t>(ordered.size(), 16u, 48u);
    std::vector<SurfacePoint> sampled;
    sampled.reserve(targetSamples);
    std::vector<Vec3> poly;
    poly.reserve(ordered.size() + (isClosed ? 1u : 0u));
    for (const SurfacePoint& p : ordered)
        poly.push_back(p.world);
    if (isClosed)
        poly.push_back(ordered.front().world);
    const float totalLen = PolylineLength(poly);
    if (totalLen <= kMinSegmentLength)
        return false;
    for (size_t i = 0; i < targetSamples; ++i) {
        const float t = isClosed
            ? static_cast<float>(i) / static_cast<float>(targetSamples)
            : static_cast<float>(i) / static_cast<float>(targetSamples - 1u);
        SurfacePoint pt = SampleSurfaceControlFrame(ordered, t);
        pt.world = SamplePolylinePoint(poly, t);
        sampled.push_back(std::move(pt));
    }

    Vec3 center{};
    for (const SurfacePoint& p : sampled)
        center += p.world;
    center = center * (1.0f / static_cast<float>(sampled.size()));

    offsetLoopId_ = loopId;
    offsetLoopStartLocal_ = startLocal;
    offsetLoopCenterWorld_ = center;
    offsetLoopClosed_ = isClosed;
    offsetLoopSource_ = std::move(sampled);
    offsetLoopPreview_.clear();
    gesture_ = Gesture::OffsetLoop;
    SetStatus(toolHost,
              "Retopo Offset Loop: move cursor outward/inward to size concentric loop; click or Enter to commit, Esc to cancel.");
    return true;
}

void RetopoTool::UpdateOffsetLoop(Vec2 screen, Vec2 local, const ViewportState& state) {
    if (gesture_ != Gesture::OffsetLoop || offsetLoopSource_.size() < 3u)
        return;

    SelectionProjector selProj(state.camera, state.width, state.height);
    const Vec2 centerScreen = selProj.ToScreen(offsetLoopCenterWorld_);
    const float startR = Distance(offsetLoopStartLocal_, centerScreen);
    const float curR = Distance(local, centerScreen);
    float signedPixels = curR - startR;
    if (std::fabs(signedPixels) < 2.0f)
        signedPixels = local.x - offsetLoopStartLocal_.x;

    float worldPerPixel = settings_.sampleSpacing * 0.05f;
    if (const std::optional<SurfacePoint> picked = projector_.PickSurface(screen)) {
        float minSourceDist = std::numeric_limits<float>::max();
        for (const SurfacePoint& p : offsetLoopSource_)
            minSourceDist = std::min(minSourceDist, Distance(p.world, picked->world));
        if (std::isfinite(minSourceDist)) {
            const float sign = signedPixels >= 0.0f ? 1.0f : -1.0f;
            worldPerPixel = 0.0f;
            signedPixels = sign * minSourceDist;
        }
    }
    const float offsetDist = worldPerPixel > 0.0f ? signedPixels * worldPerPixel : signedPixels;
    if (std::fabs(offsetDist) <= kMinSegmentLength * 10.0f) {
        offsetLoopPreview_.clear();
        return;
    }

    const size_t n = offsetLoopSource_.size();
    std::vector<SurfacePoint> candidate;
    candidate.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const SurfacePoint& prev = offsetLoopSource_[(i + n - 1u) % n];
        const SurfacePoint& cur = offsetLoopSource_[i];
        const SurfacePoint& next = offsetLoopSource_[(i + 1u) % n];
        Vec3 tangent = (i == 0u && !offsetLoopClosed_)
            ? (next.world - cur.world)
            : (i + 1u == n && !offsetLoopClosed_)
                ? (cur.world - prev.world)
                : (next.world - prev.world);
        Vec3 normal = cur.hasNormal && cur.normal.LengthSq() > 1.0e-12f
            ? cur.normal.Normalized()
            : Vec3{0.0f, 1.0f, 0.0f};
        Vec3 outward = tangent.Cross(normal);
        if (outward.LengthSq() <= 1.0e-12f)
            outward = cur.world - offsetLoopCenterWorld_;
        outward = outward.Normalized();
        if (outward.Dot(cur.world - offsetLoopCenterWorld_) < 0.0f)
            outward = outward * -1.0f;

        const Vec3 guess = cur.world + outward * offsetDist;
        SurfacePoint projected = projector_.ProjectWorldGuessToSurface(guess, cur);
        if (symmetry_.enabled && !offsetLoopClosed_ && (i == 0u || i + 1u == n)) {
            projected.world = ProjectToRetopoSymmetryPlane(symmetry_, projected.world);
            projected = ProjectSymmetryLineSurfacePoint(projected);
        }
        candidate.push_back(std::move(projected));
    }

    for (int pass = 0; pass < 2; ++pass) {
        std::vector<SurfacePoint> smoothed = candidate;
        for (size_t i = 0; i < n; ++i) {
            if (!offsetLoopClosed_ && (i == 0u || i + 1u == n))
                continue;
            const Vec3 avg =
                (candidate[(i + n - 1u) % n].world + candidate[(i + 1u) % n].world) * 0.5f;
            const Vec3 blended = Lerp(candidate[i].world, avg, 0.35f);
            smoothed[i] = projector_.ProjectWorldGuessToSurface(blended, candidate[i]);
        }
        candidate = std::move(smoothed);
    }

    if (offsetLoopClosed_ && !candidate.empty())
        candidate.push_back(candidate.front());
    offsetLoopPreview_ = std::move(candidate);
}

bool RetopoTool::FinishOffsetLoop(const ToolHost* toolHost) {
    if (gesture_ != Gesture::OffsetLoop)
        return false;
    if (offsetLoopPreview_.size() < 3u) {
        ClearGesture();
        return true;
    }

    Snapshot before = guides_.CaptureSnapshot();
    const bool hadExisting = guides_.HasUserCurves();
    bool addedAny = false;
    if (offsetLoopClosed_) {
        int sharedLoopId = 0;
        for (SliceGuideSegment& seg : BuildSliceGuideSegments(offsetLoopPreview_)) {
            const int id = AddSliceGuideSegment(std::move(seg), sharedLoopId);
            if (id >= 0) {
                if (sharedLoopId == 0)
                    sharedLoopId = id;
                addedAny = true;
            }
        }
    } else {
        SliceGuideSegment seg;
        seg.controls = offsetLoopPreview_;
        seg.closed = false;
        seg.fromClosedLoop = true;
        addedAny = AddSliceGuideSegment(std::move(seg), 0) >= 0;
    }

    if (!addedAny) {
        guides_.RestoreSnapshot(before);
        ClearGesture();
        return true;
    }

    if (hadExisting) {
        Snapshot snapped = guides_.CaptureSnapshot();
        std::string splitError;
        if (SplitRetopoNetworkIntersections(snapped, splitError) && splitError.empty()) {
            guides_.RestoreSnapshot(snapped);
            guides_.RebuildAllSegments();
        }
    }
    ApplySymmetryConstraintsToGuides();
    const bool changed = !guides_.SnapshotEquals(before, guides_.CaptureSnapshot());
    CommitGuideEdit(before, changed, "Offset Retopo Loop", toolHost);
    if (changed)
        SetStatus(toolHost, "Retopo: created concentric offset loop.");
    ClearGesture();
    return true;
}

void RetopoTool::BuildOffsetLoopOverlay(const OverlayDrawer& drawer,
                                        float clipDepthBias) const {
    if (gesture_ != Gesture::OffsetLoop || offsetLoopPreview_.size() < 2u)
        return;
    std::vector<Vec3> verts;
    std::vector<ColorRGBA8> colors;
    verts.reserve((offsetLoopPreview_.size() - 1u) * 2u);
    colors.reserve(verts.capacity());
    for (size_t i = 0; i + 1u < offsetLoopPreview_.size(); ++i) {
        verts.push_back(offsetLoopPreview_[i].world);
        verts.push_back(offsetLoopPreview_[i + 1u].world);
        colors.push_back(kSlicePreviewFrontColor);
        colors.push_back(kSlicePreviewFrontColor);
    }
    ModelingToolPreview::SubmitColoredLines(
        drawer, kRetopoGuidesChannel, verts, colors, 3.5f, "retopo", clipDepthBias);
}

bool RetopoTool::BeginLoopSlide(int loopId, Vec2 startScreen) {
    const std::optional<SurfacePoint> picked = projector_.PickSurface(startScreen);
    if (!picked)
        return false;
    const std::vector<int> loopSegs = guides_.SegmentIdsForLoop(loopId);
    if (loopSegs.empty())
        return false;

    slideLoopId_ = loopId;
    slideLoopBefore_ = guides_.CaptureSnapshot();
    slideLoopStartPoint_ = *picked;
    slideLoopOriginalAnchors_.clear();
    slideLoopOriginalControls_.clear();
    slideLoopChanged_ = false;

    std::set<int> loopAnchorIds;
    for (int segId : loopSegs) {
        if (const Segment* s = guides_.FindSegment(segId)) {
            if (s->boundary)
                continue;
            loopAnchorIds.insert(s->anchorA);
            loopAnchorIds.insert(s->anchorB);
            slideLoopOriginalControls_[s->id] = s->controls;
        }
    }
    for (int aid : loopAnchorIds) {
        if (const Anchor* a = guides_.FindAnchor(aid)) {
            if (a->boundary)
                return false;
            slideLoopOriginalAnchors_[aid] = a->point;
        }
    }
    for (const Segment& s : guides_.Segments()) {
        if (!s.patchGraph || s.boundary || slideLoopOriginalControls_.contains(s.id))
            continue;
        if (loopAnchorIds.contains(s.anchorA) || loopAnchorIds.contains(s.anchorB))
            slideLoopOriginalControls_[s.id] = s.controls;
    }

    gesture_ = Gesture::SlideLoop;
    return true;
}

void RetopoTool::UpdateLoopSlide(Vec2 screen) {
    if (gesture_ != Gesture::SlideLoop || slideLoopId_ <= 0)
        return;
    const std::optional<SurfacePoint> picked = projector_.PickSurface(screen);
    if (!picked)
        return;
    const Vec3 delta = picked->world - slideLoopStartPoint_.world;
    if (delta.LengthSq() <= 1.0e-12f)
        return;

    std::unordered_map<int, Vec3> movedAnchorDelta;
    for (const auto& [aid, origPoint] : slideLoopOriginalAnchors_) {
        if (Anchor* a = guides_.FindAnchor(aid)) {
            SurfacePoint projected =
                projector_.ProjectWorldGuessToSurface(origPoint.world + delta, origPoint);
            if (symmetry_.enabled &&
                std::fabs(RetopoSymmetrySignedCoordinate(symmetry_, origPoint.world)) <=
                    SymmetryConstraintTolerance()) {
                projected.world = ProjectToRetopoSymmetryPlane(symmetry_, projected.world);
                projected = ProjectSymmetryLineSurfacePoint(projected);
            }
            a->point = projected;
            movedAnchorDelta[aid] = projected.world - origPoint.world;
        }
    }

    for (const auto& [segId, origControls] : slideLoopOriginalControls_) {
        Segment* seg = guides_.FindSegment(segId);
        if (!seg || origControls.size() < 2u)
            continue;
        const bool isLoopSeg =
            (seg->loopId > 0 ? seg->loopId : (seg->closed ? seg->id : 0)) == slideLoopId_;
        seg->controls.resize(origControls.size());
        if (isLoopSeg) {
            for (size_t i = 0; i < origControls.size(); ++i) {
                seg->controls[i] =
                    projector_.ProjectWorldGuessToSurface(origControls[i].world + delta,
                                                          origControls[i]);
            }
        } else {
            const Vec3 dA = movedAnchorDelta.contains(seg->anchorA)
                ? movedAnchorDelta[seg->anchorA]
                : Vec3{};
            const Vec3 dB = movedAnchorDelta.contains(seg->anchorB)
                ? movedAnchorDelta[seg->anchorB]
                : Vec3{};
            for (size_t i = 0; i < origControls.size(); ++i) {
                const float t =
                    static_cast<float>(i) / static_cast<float>(origControls.size() - 1u);
                const Vec3 interpDelta = Lerp(dA, dB, t);
                seg->controls[i] =
                    projector_.ProjectWorldGuessToSurface(origControls[i].world + interpDelta,
                                                          origControls[i]);
            }
        }
        guides_.EnsureSegmentEndpointControls(*seg);
        guides_.RebuildSegment(*seg);
    }

    ApplySymmetryConstraintsToGuides();
    slideLoopChanged_ = true;
    MarkMeshPreviewDirty();
    renderer_.MarkDirty();
}

void RetopoTool::FinishLoopSlide(const ToolHost& toolHost) {
    if (!slideLoopBefore_) {
        ClearGesture();
        return;
    }
    Snapshot before = std::move(*slideLoopBefore_);
    slideLoopBefore_.reset();
    const bool changed = slideLoopChanged_ &&
        !guides_.SnapshotEquals(before, guides_.CaptureSnapshot());
    ClearGesture();
    if (changed)
        CommitGuideEdit(before, true, "Slide Retopo Loop", &toolHost);
}

bool RetopoTool::HandleCtrlClickAt(Vec2 local,
                                   const CameraState& camera,
                                   int viewportWidth,
                                   int viewportHeight,
                                   const ToolHost& toolHost) {
    EnsureMeshPreview();

    const int suppressedFaceId =
        PickSuppressedPatchMarker(local, camera, viewportWidth, viewportHeight);
    if (suppressedFaceId >= 0) {
        const Snapshot before = guides_.CaptureSnapshot();
        if (!SetActivePatchSuppressed(suppressedFaceId, false))
            return false;
        ClearTransientHover();
        CommitGuideEdit(before,
                        !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                        "Unsuppress Retopo Patch",
                        &toolHost);
        return true;
    }

    if (DeleteAnchorAt(local, camera, viewportWidth, viewportHeight, toolHost))
        return true;

    if (IsFieldGuidedMode()) {
        return DeleteSegmentAt(local,
                               camera,
                               viewportWidth,
                               viewportHeight,
                               std::max(settings_.snapPixels, 18.0f),
                               toolHost);
    }

    const float directSegmentPickPixels = std::min(settings_.snapPixels, 8.0f);
    if (DeleteSegmentAt(local, camera, viewportWidth, viewportHeight,
                        directSegmentPickPixels, toolHost)) {
        return true;
    }

    const int liveFaceId = PickLivePatchFace(local, camera, viewportWidth, viewportHeight);
    if (liveFaceId < 0) {
        return DeleteSegmentAt(local, camera, viewportWidth, viewportHeight,
                               settings_.snapPixels, toolHost);
    }

    const Snapshot before = guides_.CaptureSnapshot();
    if (!SetActivePatchSuppressed(liveFaceId, true))
        return false;
    ClearTransientHover();
    CommitGuideEdit(before,
                    !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                    "Suppress Retopo Patch",
                    &toolHost);
    return true;
}

const PatchFace* RetopoTool::FindActivePatchFace(int faceId) {
    const MeshingGuideView activeView = ActiveMeshingGuideView();
    for (const PatchFace& face : activeView.faces) {
        if (face.id == faceId)
            return &face;
    }
    return nullptr;
}

bool RetopoTool::SetActivePatchSuppressed(int faceId, bool suppressed) {
    if (const PatchFace* face = FindActivePatchFace(faceId))
        return guides_.SetPatchSuppressedByAnchorCycle(face->anchors, suppressed);
    return guides_.SetPatchSuppressed(faceId, suppressed);
}

int RetopoTool::PickSuppressedPatchMarker(Vec2 local,
                                          const CameraState& camera,
                                          int viewportWidth,
                                          int viewportHeight) {
    const MeshingGuideView guides = ActiveMeshingGuideView();
    SelectionProjector selectionProjector(camera, viewportWidth, viewportHeight);
    const float thresholdSq = kRetopoSuppressedPatchPickPixels * kRetopoSuppressedPatchPickPixels;
    float bestDistanceSq = thresholdSq;
    int bestFace = -1;

    for (const PatchFace& face : guides.faces) {
        if (!face.suppressed)
            continue;
        const std::optional<Vec3> center = PatchFaceCentroid(guides, face);
        if (!center || !selectionProjector.IsInFront(*center))
            continue;
        const Vec2 screen = selectionProjector.ToScreen(*center);
        const float distanceSq = (local - screen).LengthSq();
        if (distanceSq > bestDistanceSq)
            continue;
        bestDistanceSq = distanceSq;
        bestFace = face.id;
    }
    return bestFace;
}

int RetopoTool::PickLivePatchFace(Vec2 local,
                                  const CameraState& camera,
                                  int viewportWidth,
                                  int viewportHeight) {
    SelectionProjector selectionProjector(camera, viewportWidth, viewportHeight);
    const RetopoMeshBuildResult& preview = meshPreview_.Result();
    const MeshingGuideView activeGuides = ActiveMeshingGuideView();
    float bestDepth = std::numeric_limits<float>::max();
    int bestFace = -1;

    for (size_t faceIndex = 0; faceIndex < preview.faces.size(); ++faceIndex) {
        if (faceIndex >= preview.facePatchIds.size())
            continue;
        const int patchId = preview.facePatchIds[faceIndex];
        if (patchId < 0)
            continue;
        const PatchFace* patch = nullptr;
        for (const PatchFace& face : activeGuides.faces) {
            if (face.id == patchId) {
                patch = &face;
                break;
            }
        }
        if (!patch || patch->suppressed)
            continue;

        const std::vector<int>& face = preview.faces[faceIndex];
        if (face.size() < 3u)
            continue;
        const int firstVertex = face[0];
        if (firstVertex < 0 || static_cast<size_t>(firstVertex) >= preview.vertices.size())
            continue;

        const Vec3 p0 = preview.vertices[static_cast<size_t>(firstVertex)];
        for (size_t i = 1u; i + 1u < face.size(); ++i) {
            const int secondVertex = face[i];
            const int thirdVertex = face[i + 1u];
            if (secondVertex < 0 || thirdVertex < 0 ||
                static_cast<size_t>(secondVertex) >= preview.vertices.size() ||
                static_cast<size_t>(thirdVertex) >= preview.vertices.size()) {
                continue;
            }
            const Vec3 p1 = preview.vertices[static_cast<size_t>(secondVertex)];
            const Vec3 p2 = preview.vertices[static_cast<size_t>(thirdVertex)];
            if (!ProjectedTriangleContainsPoint(local, selectionProjector, p0, p1, p2))
                continue;
            const float depth =
                (ProjectorDepth(selectionProjector, p0) +
                 ProjectorDepth(selectionProjector, p1) +
                 ProjectorDepth(selectionProjector, p2)) /
                3.0f;
            if (depth < bestDepth) {
                bestDepth = depth;
                bestFace = patchId;
            }
        }
    }

    if (bestFace >= 0)
        return bestFace;

    std::vector<Vec3> worldBoundary;
    std::vector<Vec2> screenBoundary;
    for (const PatchFace& face : activeGuides.faces) {
        if (face.suppressed)
            continue;
        if (!BuildPatchWorldBoundary(activeGuides, face, worldBoundary))
            continue;
        if (!ProjectPatchBoundary(worldBoundary, selectionProjector, screenBoundary))
            continue;
        if (!PointInScreenPolygon(local, screenBoundary))
            continue;

        const std::optional<Vec3> center = PatchFaceCentroid(activeGuides, face);
        if (!center)
            continue;
        const float depth = ProjectorDepth(selectionProjector, *center);
        if (depth < kRetopoPickNearDepth || depth >= bestDepth)
            continue;

        bestDepth = depth;
        bestFace = face.id;
    }
    return bestFace;
}

void RetopoTool::UpdateIdleHover(Vec2 local,
                                 const CameraState& camera,
                                 int viewportWidth,
                                 int viewportHeight,
                                 bool editModifier,
                                 bool deleteModifier) {
    if (!editModifier && !deleteModifier) {
        const int boundaryAnchorId = picker_.PickBoundaryVertexAnchor(
            guides_, projector_, local, camera, viewportWidth, viewportHeight, settings_.snapPixels);
        if (boundaryAnchorId >= 0 && !guides_.AnchorParticipatesInPatchGraph(boundaryAnchorId)) {
            hover_.Clear();
            hover_.anchorId = boundaryAnchorId;
            return;
        }
    }

    picker_.UpdateHover(guides_,
                        projector_,
                        hover_,
                        local,
                        camera,
                        viewportWidth,
                        viewportHeight,
                        settings_.snapPixels,
                        true,
                        deleteModifier,
                        true);
    if (hover_.anchorId < 0 && hover_.segmentId < 0) {
        if (const auto pole = PickMeshPole(local, camera, viewportWidth, viewportHeight)) {
            hover_.polePatchId = pole->patchId;
            hover_.poleValence = pole->valence;
            hover_.poleWorld = pole->world;
            hover_.poleIsPinned = pole->isPinnedTarget;
        }
    }
}

bool RetopoTool::DeleteAnchorAt(Vec2 local,
                                const CameraState& camera,
                                int viewportWidth,
                                int viewportHeight,
                                const ToolHost& toolHost) {
    const int anchorId = picker_.PickAnchor(
        guides_, projector_, local, camera, viewportWidth, viewportHeight,
        settings_.snapPixels, false);
    if (anchorId >= 0) {
        if (const Anchor* anchor = guides_.FindAnchor(anchorId); anchor && anchor->boundary)
            return true;
        const Snapshot before = guides_.CaptureSnapshot();
        if (!guides_.DeleteAnchorById(anchorId))
            return false;

        edits_.Clear();
        picker_.UpdateHover(guides_,
                            projector_,
                            hover_,
                            local,
                            camera,
                            viewportWidth,
                            viewportHeight,
                            settings_.snapPixels,
                            true,
                            true,
                            true);
        CommitGuideEdit(before,
                        !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                        "Delete Retopo Anchor",
                        &toolHost);
        return true;
    }
    return false;
}

bool RetopoTool::DeleteSegmentAt(Vec2 local,
                                 const CameraState& camera,
                                 int viewportWidth,
                                 int viewportHeight,
                                 float thresholdPixels,
                                 const ToolHost& toolHost) {
    const std::optional<SegmentHit> hit = picker_.PickSegment(
        guides_, projector_, local, camera, viewportWidth, viewportHeight, thresholdPixels, true);
    if (!hit)
        return false;
    if (const Segment* segment = guides_.FindSegment(hit->segmentId); segment && segment->boundary)
        return true;

    const Snapshot before = guides_.CaptureSnapshot();
    if (!guides_.DeleteSegmentById(hit->segmentId))
        return false;

    edits_.Clear();
    picker_.UpdateHover(guides_,
                        projector_,
                        hover_,
                        local,
                        camera,
                        viewportWidth,
                        viewportHeight,
                        settings_.snapPixels,
                        true,
                        true,
                        true);
    CommitGuideEdit(before,
                    !guides_.SnapshotEquals(before, guides_.CaptureSnapshot()),
                    "Delete Retopo Segment",
                    &toolHost);
    return true;
}

void RetopoTool::SyncResolutionSettingsToMesh() {
    if (settings_.autoSpacing) {
        settings_.surfaceError = std::max(settings_.sampleSpacing * 0.12f, 1.0e-5f);
        settings_.minEdgeLength = 0.0f;
        settings_.maxEdgeLength = 0.0f;
    }
    meshSettings_.edgeLength = settings_.sampleSpacing;
    meshSettings_.resolutionMode = settings_.resolutionMode;
    meshSettings_.surfaceError = settings_.surfaceError;
    meshSettings_.minEdgeLength = settings_.minEdgeLength;
    meshSettings_.maxEdgeLength = settings_.maxEdgeLength;
    meshSettings_.solverMode = settings_.solverMode;
    meshSettings_.adaptiveDensity = settings_.adaptiveDensity;
    meshSettings_.guideStrength = settings_.guideStrength;
}

void RetopoTool::BeginSpineStroke(Vec2, Vec2 local, const SurfacePoint& startPoint) {
    spineRawPoints_.clear();
    spineRawPoints_.push_back(startPoint);
    lastSpineSampleLocal_ = local;
    lastSpinePreviewLocal_ = local;
    spinePreview_ = {};
    gesture_ = Gesture::DrawSpine;
}

void RetopoTool::UpdateSpineStroke(Vec2 screen, Vec2 local) {
    if (gesture_ != Gesture::DrawSpine)
        return;
    if (Distance(local, lastSpineSampleLocal_) >= 4.0f) {
        if (const std::optional<SurfacePoint> hit = projector_.PickSurface(screen)) {
            if (spineRawPoints_.empty() ||
                DistanceSq(spineRawPoints_.back().world, hit->world) > 1.0e-10f) {
                spineRawPoints_.push_back(*hit);
                lastSpineSampleLocal_ = local;
            }
        }
    }
    if (spineRawPoints_.size() >= 2u && Distance(local, lastSpinePreviewLocal_) >= 6.0f) {
        lastSpinePreviewLocal_ = local;
        RetopoAppendageOptions opts;
        opts.meshSettings = meshSettings_;
        opts.excludedObjectId = activeOutputMeshId_;
        spinePreview_ = BuildRetopoAppendageRings(spineRawPoints_, opts);
    }
}

bool RetopoTool::FinishSpineStroke(Vec2 screen,
                                   Vec2 local,
                                   const ToolHost& toolHost) {
    if (gesture_ != Gesture::DrawSpine)
        return false;
    if (const std::optional<SurfacePoint> hit = projector_.PickSurface(screen)) {
        if (spineRawPoints_.empty() ||
            DistanceSq(spineRawPoints_.back().world, hit->world) > 1.0e-10f) {
            spineRawPoints_.push_back(*hit);
        }
    }

    if (Distance(local, pointerDownLocal_) <= kClickMovementPixels || spineRawPoints_.size() < 2u) {
        selectedGuideIds_.clear();
        renderer_.MarkDirty();
        ClearGesture();
        return true;
    }

    RetopoAppendageOptions opts;
    opts.meshSettings = meshSettings_;
    opts.excludedObjectId = activeOutputMeshId_;
    spinePreview_ = BuildRetopoAppendageRings(spineRawPoints_, opts);

    if (spinePreview_.rings.empty()) {
        if (!spinePreview_.status.empty())
            SetStatus(&toolHost, spinePreview_.status, CLAY_SEVERITY_WARNING);
        ClearGesture();
        return true;
    }

    const Snapshot before = guides_.CaptureSnapshot();
    const bool hadExisting = guides_.HasUserCurves();
    int emittedRings = 0;
    int cappedRings = 0;

    for (const RetopoAppendageRing& ring : spinePreview_.rings) {
        if (ring.points.size() < 3u)
            continue;
        std::vector<SurfacePoint> closedControls = ring.points;
        closedControls.push_back(closedControls.front());
        int sharedLoopId = 0;
        for (SliceGuideSegment& seg : BuildSliceGuideSegments(closedControls)) {
            const int id = AddSliceGuideSegment(std::move(seg), sharedLoopId);
            if (id >= 0 && sharedLoopId == 0)
                sharedLoopId = id;
        }
        if (sharedLoopId > 0) {
            ++emittedRings;
            if (ring.autoCap && !guides_.IsLoopCapped(sharedLoopId)) {
                guides_.ToggleLoopCap(sharedLoopId);
                ++cappedRings;
            }
        }
    }

    if (emittedRings == 0) {
        guides_.RestoreSnapshot(before);
        SetStatus(&toolHost,
                  "Appendage spine could not emit valid flow loops.",
                  CLAY_SEVERITY_WARNING);
        ClearGesture();
        return true;
    }

    if (hadExisting) {
        Snapshot snapped = guides_.CaptureSnapshot();
        std::string splitError;
        if (SplitRetopoNetworkIntersections(snapped, splitError) && splitError.empty()) {
            guides_.RestoreSnapshot(snapped);
            guides_.RebuildAllSegments();
        }
    }

    ApplySymmetryConstraintsToGuides();
    const bool changed = !guides_.SnapshotEquals(before, guides_.CaptureSnapshot());
    CommitGuideEdit(before, changed, "Emit Retopo Appendage Spine Loops", &toolHost);
    if (changed) {
        char msg[160];
        if (cappedRings > 0) {
            std::snprintf(msg, sizeof(msg),
                          "Retopo: emitted %d appendage loop%s (%d auto-capped tip%s).",
                          emittedRings, emittedRings == 1 ? "" : "s",
                          cappedRings, cappedRings == 1 ? "" : "s");
        } else {
            std::snprintf(msg, sizeof(msg),
                          "Retopo: emitted %d appendage loop%s.",
                          emittedRings, emittedRings == 1 ? "" : "s");
        }
        SetStatus(&toolHost, msg);
    }
    ClearGesture();
    return true;
}

void RetopoTool::BuildSpineStrokeOverlay(const OverlayDrawer& drawer,
                                         float clipDepthBias) const {
    if (gesture_ != Gesture::DrawSpine)
        return;

    std::vector<Vec3> verts;
    std::vector<ColorRGBA8> colors;

    if (spineRawPoints_.size() >= 2u) {
        for (size_t i = 0; i + 1u < spineRawPoints_.size(); ++i) {
            verts.push_back(spineRawPoints_[i].world);
            verts.push_back(spineRawPoints_[i + 1u].world);
            colors.push_back(kSpineStrokeColor);
            colors.push_back(kSpineStrokeColor);
        }
    }

    if (spinePreview_.centerline.size() >= 2u) {
        for (size_t i = 0; i + 1u < spinePreview_.centerline.size(); ++i) {
            verts.push_back(spinePreview_.centerline[i]);
            verts.push_back(spinePreview_.centerline[i + 1u]);
            colors.push_back(kSpineCenterlineColor);
            colors.push_back(kSpineCenterlineColor);
        }
    }

    for (const RetopoAppendageRing& ring : spinePreview_.rings) {
        if (ring.points.size() < 3u)
            continue;
        const ColorRGBA8 ringColor =
            ring.autoCap ? kSpineAutoCapRingColor : kSlicePreviewFrontColor;
        for (size_t i = 0; i < ring.points.size(); ++i) {
            verts.push_back(ring.points[i].world);
            verts.push_back(ring.points[(i + 1u) % ring.points.size()].world);
            colors.push_back(ringColor);
            colors.push_back(ringColor);
        }
    }

    if (!verts.empty()) {
        ModelingToolPreview::SubmitColoredLines(
            drawer, kRetopoGuidesChannel, verts, colors, 3.2f, "retopo", clipDepthBias);
    }
}

bool RegisterRetopoTool(const HostContext& host,
                        ToolsRegistry& toolsRegistry,
                        std::string& outError) {
    ViewportToolSpec<RetopoTool> spec;
    spec.toolId = "retopo";
    spec.displayName = "Retopo";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 214;
    spec.flags = CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER;
    spec.contextualHelpBody =
        "Choose Field Guided or Manual Patch at the top of the Property Editor. "
        "In Field Guided mode, the full surface is automatically retopologized into pure quads "
        "with curvature- and thickness-adaptive density: LMB-drag (on the mesh or across from empty space "
        "to slice a loop) draws amber Flow Guides that softly steer edge flow; toggle Hard Edge or hold "
        "Shift+LMB (on bare mesh or from empty space to slice a loop) to place emerald Hard Edges that "
        "become exact mesh edges; Ctrl+click deletes any guide. "
        "In Manual Patch mode, draw guide paths, switch to Spine mode (or hold Shift on bare mesh) "
        "for appendage rings, or drag from empty space to slice closed flow loops. Double-click or press L "
        "to select a loop, O to offset, K to toggle quad cap, Tab to cycle patch patterns, C to toggle "
        "Smooth/Corner, and drag 3/5-valence pole dots to steer pole placement.";

    spec.onActivate = [](RetopoTool& tool, const ToolHost& h) {
        tool.Activate(h);
    };
    spec.onDeactivate = [](RetopoTool& tool, const ToolHost& h) {
        tool.Deactivate(h);
    };
    spec.onUpdate = [](RetopoTool& tool, const ToolHost& h) {
        tool.Update(h);
    };
    spec.onSceneWillChange = [](RetopoTool& tool) {
        tool.OnSceneWillChange();
    };
    spec.onHistoryChanged = [](RetopoTool& tool, const ToolHost& h) {
        tool.OnHistoryChanged(h);
    };
    spec.applyToolSession = [](RetopoTool& tool, const ToolHost& h) {
        tool.ApplyToolSession(h);
    };
    spec.cancelToolSession = [](RetopoTool& tool, const ToolHost& h) {
        tool.CancelToolSession(h);
    };
    spec.onPointerDown = [](RetopoTool& tool, const ClayToolPointerEvent& ev, const ToolHost& h) {
        return tool.OnPointerDown(ev, h);
    };
    spec.onPointerMove = [](RetopoTool& tool, const ClayToolPointerEvent& ev, const ToolHost& h) {
        return tool.OnPointerMove(ev, h);
    };
    spec.onPointerUp = [](RetopoTool& tool, const ClayToolPointerEvent& ev, const ToolHost& h) {
        return tool.OnPointerUp(ev, h);
    };
    spec.onKeyDown = [](RetopoTool& tool, ClayKeyCode keyCode, uint32_t modifiers, const ClayViewportCamera& view, const ToolHost& h) {
        return tool.OnKeyDown(keyCode, modifiers, view, h);
    };
    spec.onDrawOverlay = [](RetopoTool& tool, const ClayViewportCamera& view, const OverlayDrawer& dl, const ToolHost& h) {
        tool.BuildViewportOverlay(view, dl, h);
    };
    spec.collectOptions = [](const RetopoTool& tool, std::vector<ToolOptionValue>& options) {
        tool.BuildPropertyEditorOptions(options);
    };
    spec.onOptionChanged = [](RetopoTool& tool, const std::string& id, const ClayToolOptionDesc& val, const ToolHost& h) {
        tool.OnOptionChanged(id, val, h);
    };
    spec.queryDebugStateJson = [](const RetopoTool& tool) {
        return tool.QueryToolDebugStateJson();
    };
    spec.collectHotkeyHints = [](const RetopoTool& tool, std::vector<HotkeyHintSpec>& hints) {
        tool.CollectHotkeyHints(hints);
    };
    spec.onCancelSelectionGesture = [](RetopoTool& tool, const ToolHost& h) {
        tool.CancelSelectionGesture(h);
    };
    spec.onDrawPropertyUi = [](RetopoTool& tool, const UiBuilder& ui, const ToolHost& h) {
        return tool.DrawPropertyEditorUI(ui, h);
    };
    spec.isActive = [](const RetopoTool& tool) {
        return tool.IsActive();
    };

    return toolsRegistry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::retopo
