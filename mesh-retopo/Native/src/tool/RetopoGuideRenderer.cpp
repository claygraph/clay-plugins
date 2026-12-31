#include "tool/RetopoGuideRenderer.h"

#include "RetopoPreviewHelpers.h"
#include "tool/RetopoConstants.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoStrokeBuilder.h"
#include "tool/RetopoSurfaceProjector.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace clay::retopo {
namespace {

constexpr const char* kRetopoGuidesChannel = "mesh.retopo.guides";
constexpr const char* kRetopoOverlayChannel = "mesh.retopo.overlay";
constexpr const char* kRetopoSuppressedPatchMarkerChannel =
    "mesh.retopo.suppressedPatchMarkers";

struct CameraBillboardFrame {
    Vec3 right{1.0f, 0.0f, 0.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};
    Vec3 forward{0.0f, 0.0f, -1.0f};
};

CameraBillboardFrame BuildBillboardFrame(const CameraState& camera) {
    CameraBillboardFrame frame;
    Vec3 forward = camera.target - camera.position;
    if (forward.LengthSq() > 1.0e-12f)
        frame.forward = forward.Normalized();

    Vec3 right = frame.forward.Cross(camera.up);
    if (right.LengthSq() <= 1.0e-12f)
        right = {1.0f, 0.0f, 0.0f};
    else
        right = right.Normalized();

    Vec3 up = right.Cross(frame.forward);
    if (up.LengthSq() <= 1.0e-12f)
        up = {0.0f, 1.0f, 0.0f};
    else
        up = up.Normalized();

    frame.right = right;
    frame.up = up;
    return frame;
}

void DestroyRetainedHandle(ClayOverlayResourceHandle& handle) noexcept {
    if (handle == CLAY_INVALID_HANDLE)
        return;
    const auto& host = GetRetopoHost();
    if (host.overlayApi && host.overlayApi->destroy_retained_geometry && host.host.Owner())
        (void)host.overlayApi->destroy_retained_geometry(host.host.Owner(), handle);
    handle = CLAY_INVALID_HANDLE;
}

bool UpdateRetainedHandle(ClayOverlayResourceHandle& handle,
                          const char* debugName,
                          ClayOverlayTopology topology,
                          std::span<const Vec3> vertices,
                          std::span<const ColorRGBA8> colors,
                          uint64_t revision) noexcept {
    static_assert(sizeof(Vec3) == sizeof(float) * 3u);
    static_assert(sizeof(ColorRGBA8) == sizeof(ClayColorRgba8));

    const auto& host = GetRetopoHost();
    const ClayOverlayApi* api = host.overlayApi;
    ClayOwnerToken owner = host.host.Owner();
    if (!api || !owner || !api->create_retained_geometry || !api->update_retained_geometry)
        return false;

    if (vertices.empty()) {
        DestroyRetainedHandle(handle);
        return true;
    }

    auto createIfNeeded = [&]() -> bool {
        if (handle != CLAY_INVALID_HANDLE)
            return true;
        clay::ext::ErrorScope err;
        return api->create_retained_geometry(
                   owner, debugName, static_cast<uint32_t>(topology), 3u, CLAY_FALSE, &handle, err.Raw()) ==
               CLAY_OK &&
               handle != CLAY_INVALID_HANDLE;
    };

    if (!createIfNeeded())
        return false;

    const float* posPtr = reinterpret_cast<const float*>(vertices.data());
    const ClayColorRgba8* colPtr =
        colors.size() == vertices.size()
            ? reinterpret_cast<const ClayColorRgba8*>(colors.data())
            : nullptr;
    ClayStatus st = api->update_retained_geometry(
        owner, handle, posPtr, colPtr, static_cast<uint32_t>(vertices.size()), revision);
    if (st == CLAY_ERR_NOT_FOUND) {
        DestroyRetainedHandle(handle);
        if (!createIfNeeded())
            return false;
        st = api->update_retained_geometry(
            owner, handle, posPtr, colPtr, static_cast<uint32_t>(vertices.size()), revision);
    }
    return st == CLAY_OK;
}

float WorldRadiusForPixels(const CameraState& camera,
                           Vec3 world,
                           int viewportHeight,
                           float pixels) {
    if (viewportHeight <= 0)
        return 0.01f;

    if (camera.projection == CameraProjection::Orthographic) {
        const float worldPerPixel =
            (camera.fovy * 2.0f) / static_cast<float>(viewportHeight);
        return worldPerPixel * pixels;
    }

    Vec3 forward = camera.target - camera.position;
    if (forward.LengthSq() <= 1.0e-12f)
        forward = {0.0f, 0.0f, -1.0f};
    else
        forward = forward.Normalized();

    const float viewDistance =
        std::max(0.001f, std::fabs((world - camera.position).Dot(forward)));
    const float halfFov = camera.fovy * 0.5f * (kPi / 180.0f);
    const float worldPerPixel =
        (2.0f * viewDistance * std::tan(halfFov)) /
        static_cast<float>(viewportHeight);
    return worldPerPixel * pixels;
}

void AppendFilledCircle3D(std::vector<Vec3>& vertices,
                          std::vector<ColorRGBA8>& colors,
                          Vec3 center,
                          const CameraBillboardFrame& frame,
                          float radius,
                          ColorRGBA8 color) {
    for (int i = 0; i < ModelingToolPreview::kCircleSegments; ++i) {
        const float a0 =
            static_cast<float>(i) /
            static_cast<float>(ModelingToolPreview::kCircleSegments) *
            kPi * 2.0f;
        const float a1 =
            static_cast<float>(i + 1) /
            static_cast<float>(ModelingToolPreview::kCircleSegments) *
            kPi * 2.0f;
        const Vec3 p0 = center +
                        frame.right * (std::cos(a0) * radius) +
                        frame.up * (std::sin(a0) * radius);
        const Vec3 p1 = center +
                        frame.right * (std::cos(a1) * radius) +
                        frame.up * (std::sin(a1) * radius);
        vertices.push_back(center);
        vertices.push_back(p0);
        vertices.push_back(p1);
        colors.push_back(color);
        colors.push_back(color);
        colors.push_back(color);
    }
}

void AppendCircleOutline3D(std::vector<Vec3>& vertices,
                           std::vector<ColorRGBA8>& colors,
                           Vec3 center,
                           const CameraBillboardFrame& frame,
                           float radius,
                           ColorRGBA8 color) {
    for (int i = 0; i < ModelingToolPreview::kCircleSegments; ++i) {
        const float a0 =
            static_cast<float>(i) /
            static_cast<float>(ModelingToolPreview::kCircleSegments) *
            kPi * 2.0f;
        const float a1 =
            static_cast<float>(i + 1) /
            static_cast<float>(ModelingToolPreview::kCircleSegments) *
            kPi * 2.0f;
        vertices.push_back(center +
                           frame.right * (std::cos(a0) * radius) +
                           frame.up * (std::sin(a0) * radius));
        vertices.push_back(center +
                           frame.right * (std::cos(a1) * radius) +
                           frame.up * (std::sin(a1) * radius));
        colors.push_back(color);
        colors.push_back(color);
    }
}

void AppendPreviewPoint3D(std::vector<Vec3>& fillVertices,
                          std::vector<ColorRGBA8>& fillColors,
                          std::vector<Vec3>& lineVertices,
                          std::vector<ColorRGBA8>& lineColors,
                          Vec3 center,
                          const CameraBillboardFrame& frame,
                          float radius,
                          ModelingToolPreview::PreviewPointState state) {
    ColorRGBA8 fill = ModelingToolPreview::kPreviewPointFreeFill;
    ColorRGBA8 outline = ModelingToolPreview::kPreviewPointFreeOutline;
    float scale = 1.0f;

    switch (state) {
    case ModelingToolPreview::PreviewPointState::Welded:
        fill = ModelingToolPreview::kPreviewPointWeldedFill;
        outline = ModelingToolPreview::kPreviewPointWeldedOutline;
        break;
    case ModelingToolPreview::PreviewPointState::Active:
        fill = ModelingToolPreview::kPreviewPointActiveFill;
        outline = ModelingToolPreview::kPreviewPointActiveOutline;
        scale = 1.12f;
        break;
    case ModelingToolPreview::PreviewPointState::Hovered:
        fill = ModelingToolPreview::kPreviewPointHoverFill;
        outline = ModelingToolPreview::kPreviewPointHoverOutline;
        scale = 1.12f;
        break;
    case ModelingToolPreview::PreviewPointState::WeldTarget:
        fill = ModelingToolPreview::kPreviewPointWeldTargetFill;
        outline = ModelingToolPreview::kPreviewPointWeldTargetOutline;
        scale = 1.24f;
        break;
    case ModelingToolPreview::PreviewPointState::Invalid:
        fill = ModelingToolPreview::kPreviewPointInvalidFill;
        outline = ModelingToolPreview::kPreviewPointInvalidOutline;
        scale = 1.12f;
        break;
    case ModelingToolPreview::PreviewPointState::Free:
        break;
    }

    AppendFilledCircle3D(fillVertices, fillColors, center, frame, radius * scale, fill);
    AppendCircleOutline3D(lineVertices, lineColors, center, frame, radius * (scale + 0.16f), outline);
}

void AppendColoredPreviewPoint3D(std::vector<Vec3>& fillVertices,
                                 std::vector<ColorRGBA8>& fillColors,
                                 std::vector<Vec3>& lineVertices,
                                 std::vector<ColorRGBA8>& lineColors,
                                 Vec3 center,
                                 const CameraBillboardFrame& frame,
                                 float radius,
                                 ColorRGBA8 fill,
                                 ColorRGBA8 outline) {
    AppendFilledCircle3D(fillVertices, fillColors, center, frame, radius * 1.12f, fill);
    AppendCircleOutline3D(lineVertices, lineColors, center, frame, radius * 1.28f, outline);
}

void AppendSuppressedPatchMarker3D(std::vector<Vec3>& lineVertices,
                                   std::vector<ColorRGBA8>& lineColors,
                                   Vec3 center,
                                   const CameraBillboardFrame& frame,
                                   float radius) {
    const Vec3 diagonalA = (frame.right + frame.up).Normalized() * radius;
    const Vec3 diagonalB = (frame.right - frame.up).Normalized() * radius;

    lineVertices.push_back(center - diagonalA);
    lineVertices.push_back(center + diagonalA);
    lineVertices.push_back(center - diagonalB);
    lineVertices.push_back(center + diagonalB);
    lineColors.push_back(kSuppressedPatchMarkerColor);
    lineColors.push_back(kSuppressedPatchMarkerColor);
    lineColors.push_back(kSuppressedPatchMarkerColor);
    lineColors.push_back(kSuppressedPatchMarkerColor);
}

} // namespace

RetopoGuideRenderer::~RetopoGuideRenderer() {
    ReleaseRetainedResources();
}

void RetopoGuideRenderer::Clear() {
    ReleaseRetainedResources();
    retainedGuideLineVerts_.clear();
    retainedGuideLineColors_.clear();
    retainedSamplePointVerts_.clear();
    retainedHighlightLineVerts_.clear();
    retainedHighlightLineColors_.clear();
    lineScratch_.clear();
    lineColorScratch_.clear();
    sampleDotScratch_.clear();
    sampleDotColorScratch_.clear();
    overlayFillScratch_.clear();
    overlayFillColorScratch_.clear();
    overlayLineScratch_.clear();
    overlayLineColorScratch_.clear();
    suppressedMarkerFillScratch_.clear();
    suppressedMarkerFillColorScratch_.clear();
    suppressedMarkerLineScratch_.clear();
    suppressedMarkerLineColorScratch_.clear();
    staticGuidesDirty_ = true;
    highlightGuidesDirty_ = true;
    retainedSelectedGuides_.clear();
    retainedHighlightActiveSegmentId_ = -1;
    retainedHighlightHoverSegmentId_ = -1;
    retainedHighlightHoverLine_ = false;
    retainedHighlightDeleteModifier_ = false;
}

void RetopoGuideRenderer::MarkDirty() {
    staticGuidesDirty_ = true;
    highlightGuidesDirty_ = true;
}

void RetopoGuideRenderer::ReleaseRetainedResources() {
    DestroyRetainedHandle(retainedGuideLines_);
    DestroyRetainedHandle(retainedSamplePoints_);
    DestroyRetainedHandle(retainedHighlightLines_);
}

void RetopoGuideRenderer::BuildGuides(
    const clay::ext::OverlayDrawer& drawer,
    const ClayViewportCamera& view,
    const RetopoGuideModel& guides,
    const RetopoStrokeBuilder& strokes,
    const RetopoSurfaceProjector& projector,
    const HoverState& hover,
    int activeSegmentId,
    const std::vector<Vec3>& boundaryPreviewPoints,
    const RetopoMeshSettings& meshSettings,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float clipDepthBias,
    std::span<const int> selectedGuides,
    const std::unordered_map<int, int>* resolvedCounts,
    std::optional<ColorRGBA8> activeStrokeColorOverride) {
    viewportWidth = std::max(1, viewportWidth);
    viewportHeight = std::max(1, viewportHeight);

    auto appendPolyline = [&](const std::vector<Vec3>& points, ColorRGBA8 color) {
        if (points.size() < 2u)
            return;
        for (size_t i = 0; i + 1u < points.size(); ++i) {
            lineScratch_.push_back(points[i]);
            lineScratch_.push_back(points[i + 1u]);
            lineColorScratch_.push_back(color);
            lineColorScratch_.push_back(color);
        }
    };

    auto appendRetainedSegmentPolyline = [&](const Segment& segment, ColorRGBA8 color) {
        for (size_t i = 0; i + 1u < segment.renderPoints.size(); ++i) {
            retainedGuideLineVerts_.push_back(segment.renderPoints[i]);
            retainedGuideLineVerts_.push_back(segment.renderPoints[i + 1u]);
            retainedGuideLineColors_.push_back(color);
            retainedGuideLineColors_.push_back(color);
        }
    };

    auto appendRetainedHighlightPolyline = [&](const Segment& segment, ColorRGBA8 color) {
        for (size_t i = 0; i + 1u < segment.renderPoints.size(); ++i) {
            retainedHighlightLineVerts_.push_back(segment.renderPoints[i]);
            retainedHighlightLineVerts_.push_back(segment.renderPoints[i + 1u]);
            retainedHighlightLineColors_.push_back(color);
            retainedHighlightLineColors_.push_back(color);
        }
    };

    const bool allowGpuUpdates = drawer.AllowGpuResourceUpdates();
    if (retainedSolverMode_ != meshSettings.solverMode) {
        staticGuidesDirty_ = true;
        retainedSolverMode_ = meshSettings.solverMode;
    }

    if (staticGuidesDirty_ && allowGpuUpdates) {
        retainedGuideLineVerts_.clear();
        retainedGuideLineColors_.clear();
        retainedSamplePointVerts_.clear();

        size_t lineVertexReserve = 0;
        for (const Segment& segment : guides.Segments()) {
            if (SegmentRenderable(segment))
                lineVertexReserve += (segment.renderPoints.size() - 1u) * 2u;
        }
        retainedGuideLineVerts_.reserve(lineVertexReserve);
        retainedGuideLineColors_.reserve(lineVertexReserve);

        const bool fieldGuidedMode =
            meshSettings.solverMode == RetopoSolverMode::FieldGuided;
        for (const Segment& segment : guides.Segments()) {
            if (!SegmentRenderable(segment))
                continue;
            const bool passiveBoundary = segment.boundary && !segment.patchGraph;
            const bool isLoop = !segment.boundary && (segment.loopId > 0 || segment.closed);
            ColorRGBA8 baseColor = kCurveColor;
            if (passiveBoundary) {
                baseColor = kBoundaryCurveColor;
            } else if (fieldGuidedMode) {
                baseColor = segment.hardEdge ? kHardEdgeColor : kFlowGuideColor;
            } else {
                baseColor = isLoop ? kLoopCurveColor : kCurveColor;
            }
            appendRetainedSegmentPolyline(segment, baseColor);
        }

        const std::unordered_map<int, RetopoSegmentSamplePlan> samplePlans =
            BuildRetopoSegmentSamplePlans(guides.GetMeshingView(), meshSettings);
        size_t sampleReserve = 0;
        for (const auto& entry : samplePlans)
            sampleReserve += entry.second.samples.size();
        retainedSamplePointVerts_.reserve(sampleReserve);
        for (const Segment& segment : guides.Segments()) {
            if (!segment.patchGraph || !SegmentRenderable(segment))
                continue;
            if (fieldGuidedMode && !segment.hardEdge)
                continue;
            const auto found = samplePlans.find(segment.id);
            if (found == samplePlans.end())
                continue;
            for (const RetopoSegmentSample& sample : found->second.samples)
                retainedSamplePointVerts_.push_back(sample.point.world);
        }

        ++retainedGeometryRevision_;
        (void)UpdateRetainedHandle(
            retainedGuideLines_,
            "retopo.guides.lines",
            CLAY_OVERLAY_TOPO_LINES,
            retainedGuideLineVerts_,
            retainedGuideLineColors_,
            retainedGeometryRevision_ ^ 0x9e3779b97f4a7c15ull);
        (void)UpdateRetainedHandle(
            retainedSamplePoints_,
            "retopo.guides.sample_points",
            CLAY_OVERLAY_TOPO_POINTS,
            retainedSamplePointVerts_,
            {},
            retainedGeometryRevision_ ^ 0xbf58476d1ce4e5b9ull);
        staticGuidesDirty_ = false;
    }

    const Mat4 worldMvp = ModelingToolPreview::ViewProjectionForWorld(view);
    const auto submitRetained = [&](ClayOverlayResourceHandle handle,
                                    ColorRGBA8 color,
                                    float lineWidth,
                                    float pointSize) {
        if (handle == CLAY_INVALID_HANDLE)
            return;
        ClayOverlayStyle style{};
        style.struct_size = sizeof(ClayOverlayStyle);
        style.color = ToColor4(color);
        style.line_width_px = lineWidth;
        style.point_size_px = pointSize;
        style.blend_mode = static_cast<uint32_t>(CLAY_OVERLAY_BLEND_ALPHA);
        style.write_depth = CLAY_FALSE;
        style.point_shape = static_cast<uint32_t>(CLAY_OVERLAY_POINT_SQUARE);
        style.depth_bias = clipDepthBias;
        style.instance_scale = 1.0f;
        drawer.DrawRetained(kRetopoGuidesChannel, handle, worldMvp, &style, "retopo");
    };

    auto labelCount = [&](int id) {
        const Segment* segment = guides.FindSegment(id);
        if (!segment || !SegmentRenderable(*segment))
            return;
        if (meshSettings.solverMode == RetopoSolverMode::FieldGuided && !segment->hardEdge) {
            drawer.Text(kRetopoGuidesChannel,
                        SamplePolylinePoint(segment->renderPoints, 0.5f),
                        "Flow Guide",
                        ToColor4(kFlowGuideColor),
                        0.0f,
                        false,
                        false,
                        "retopo");
            return;
        }
        int count = segment->divisions;
        if (!count && resolvedCounts) {
            const auto at = resolvedCounts->find(id);
            if (at != resolvedCounts->end())
                count = at->second;
        }
        if (!count) {
            count = std::clamp(
                static_cast<int>(std::round(std::min(
                    4096.0f,
                    PolylineLength(segment->renderPoints) / std::max(meshSettings.edgeLength, 1.0e-5f)))),
                segment->closed ? 4 : 1,
                4096);
        }
        const std::string label =
            (meshSettings.solverMode == RetopoSolverMode::FieldGuided ? "Hard Edge: " : "") +
            std::to_string(count) + " divisions" + (segment->divisions ? " (Explicit)" : " (Auto)");
        drawer.Text(kRetopoGuidesChannel,
                    SamplePolylinePoint(segment->renderPoints, 0.5f),
                    label,
                    ToColor4(ColorRGBA8{255, 230, 190, 255}),
                    0.0f,
                    false,
                    false,
                    "retopo");
    };
    for (int id : selectedGuides)
        labelCount(id);
    if (hover.segmentId >= 0 &&
        std::find(selectedGuides.begin(), selectedGuides.end(), hover.segmentId) == selectedGuides.end()) {
        labelCount(hover.segmentId);
    }

    const bool hoverLine = hover.segmentLine;
    const int hoverSegmentId = hoverLine ? hover.segmentId : -1;
    const bool highlightKeyChanged =
        !std::equal(selectedGuides.begin(), selectedGuides.end(),
                    retainedSelectedGuides_.begin(), retainedSelectedGuides_.end()) ||
        retainedHighlightActiveSegmentId_ != activeSegmentId ||
        retainedHighlightHoverSegmentId_ != hoverSegmentId ||
        retainedHighlightHoverLine_ != hoverLine ||
        retainedHighlightDeleteModifier_ != hover.deleteModifier;
    if ((highlightGuidesDirty_ || highlightKeyChanged) && allowGpuUpdates) {
        retainedHighlightLineVerts_.clear();
        retainedHighlightLineColors_.clear();

        for (int id : selectedGuides) {
            if (const Segment* segment = guides.FindSegment(id);
                segment && SegmentRenderable(*segment)) {
                appendRetainedHighlightPolyline(*segment, ColorRGBA8{255, 140, 56, 255});
            }
        }
        if (activeSegmentId >= 0) {
            if (const Segment* segment = guides.FindSegment(activeSegmentId);
                segment && SegmentRenderable(*segment)) {
                appendRetainedHighlightPolyline(*segment, kCurveHoverColor);
            }
        }
        if (hoverLine && hoverSegmentId != activeSegmentId) {
            if (const Segment* segment = guides.FindSegment(hoverSegmentId)) {
                const bool passiveBoundary = segment->boundary && !segment->patchGraph;
                const ColorRGBA8 color =
                    hover.deleteModifier && segment->patchGraph
                        ? kCurveDeleteHoverColor
                        : (passiveBoundary ? kBoundaryCurveHoverColor : kCurveHoverColor);
                const int hoverLoopId =
                    !segment->boundary && segment->loopId > 0 ? segment->loopId : 0;
                if (hoverLoopId > 0 && !hover.deleteModifier) {
                    for (const Segment& sibling : guides.Segments()) {
                        if (sibling.id != segment->id && sibling.patchGraph &&
                            !sibling.boundary && sibling.loopId == hoverLoopId &&
                            SegmentRenderable(sibling)) {
                            appendRetainedHighlightPolyline(sibling, kLoopSiblingHoverColor);
                        }
                    }
                }
                if (SegmentRenderable(*segment))
                    appendRetainedHighlightPolyline(*segment, color);
            }
        }

        ++retainedHighlightRevision_;
        (void)UpdateRetainedHandle(
            retainedHighlightLines_,
            "retopo.guides.highlight_lines",
            CLAY_OVERLAY_TOPO_LINES,
            retainedHighlightLineVerts_,
            retainedHighlightLineColors_,
            retainedHighlightRevision_ ^ 0x2545f4914f6cdd1dull);

        retainedSelectedGuides_.assign(selectedGuides.begin(), selectedGuides.end());
        retainedHighlightActiveSegmentId_ = activeSegmentId;
        retainedHighlightHoverSegmentId_ = hoverSegmentId;
        retainedHighlightHoverLine_ = hoverLine;
        retainedHighlightDeleteModifier_ = hover.deleteModifier;
        highlightGuidesDirty_ = false;
    }

    submitRetained(retainedGuideLines_, {255, 255, 255, 255}, 3.0f, 1.0f);
    submitRetained(retainedHighlightLines_, {255, 255, 255, 255}, 3.0f, 1.0f);
    submitRetained(retainedSamplePoints_, {0, 0, 0, 255}, 1.0f, 6.4f);

    lineScratch_.clear();
    lineColorScratch_.clear();
    sampleDotScratch_.clear();
    sampleDotColorScratch_.clear();

    size_t transientLineReserve = 0;
    if (strokes.Samples().size() >= 2u)
        transientLineReserve += (strokes.Samples().size() - 1u) * 2u;
    if (boundaryPreviewPoints.size() >= 2u)
        transientLineReserve += (boundaryPreviewPoints.size() - 1u) * 2u;

    lineScratch_.reserve(transientLineReserve);
    lineColorScratch_.reserve(transientLineReserve);

    appendPolyline(boundaryPreviewPoints, kBoundaryCurveHoverColor);

    std::vector<Vec3> strokeRender;
    if (boundaryPreviewPoints.size() < 2u && strokes.Samples().size() >= 2u) {
        strokeRender = strokes.BuildPreviewRenderPoints(
            projector, camera, viewportWidth, viewportHeight);
        appendPolyline(strokeRender, activeStrokeColorOverride.value_or(kStrokeColor));
    }

    if (strokeRender.size() >= 2u) {
        const CameraBillboardFrame billboard = BuildBillboardFrame(camera);
        const ColorRGBA8 dotColor{0, 0, 0, 255};
        const float dotPixels = 3.2f;
        auto appendSampleDot = [&](Vec3 world) {
            const float radius = WorldRadiusForPixels(camera, world, viewportHeight, dotPixels);
            AppendFilledCircle3D(
                sampleDotScratch_, sampleDotColorScratch_, world, billboard, radius, dotColor);
        };
        const float length = PolylineLength(strokeRender);
        const int divisions = std::max(
            1,
            static_cast<int>(std::round(length / std::max(meshSettings.edgeLength, 0.001f))));
        for (int i = 0; i <= divisions; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(divisions);
            appendSampleDot(SamplePolylinePoint(strokeRender, t));
        }
    }

    if (!lineScratch_.empty()) {
        ModelingToolPreview::SubmitColoredLines(
            drawer, kRetopoGuidesChannel, lineScratch_, lineColorScratch_,
            3.0f, "retopo", clipDepthBias);
    }
    if (!sampleDotScratch_.empty()) {
        ModelingToolPreview::SubmitColoredTriangles(
            drawer, kRetopoGuidesChannel, sampleDotScratch_, sampleDotColorScratch_,
            "retopo", clipDepthBias);
    }
}

void RetopoGuideRenderer::BuildOverlay(
    const clay::ext::OverlayDrawer& drawer,
    const RetopoGuideModel& guides,
    const RetopoStrokeBuilder& strokes,
    const HoverState& hover,
    int activeAnchorId,
    const std::vector<Vec3>& boundaryCandidatePoints,
    MeshingGuideView activePatchView,
    const std::optional<SurfacePoint>& symmetryLinePreselectPoint,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    float clipDepthBias,
    std::span<const StrokeMergeIndicator> mergeIndicators,
    std::span<const RetopoMeshPole> poles,
    int activePolePatchId) {
    const bool hasStrokeStartPreview = !strokes.Samples().empty();
    if (guides.Anchors().empty() && !hover.hasSegmentHit &&
        !hasStrokeStartPreview && boundaryCandidatePoints.empty() &&
        !symmetryLinePreselectPoint && mergeIndicators.empty() &&
        poles.empty()) {
        return;
    }

    viewportWidth = std::max(1, viewportWidth);
    viewportHeight = std::max(1, viewportHeight);
    SelectionProjector selectionProjector(camera, viewportWidth, viewportHeight);
    const size_t suppressedPatchCount = static_cast<size_t>(std::count_if(
        activePatchView.faces.begin(),
        activePatchView.faces.end(),
        [](const PatchFace& face) { return face.suppressed; }));

    overlayFillScratch_.clear();
    overlayFillColorScratch_.clear();
    overlayLineScratch_.clear();
    overlayLineColorScratch_.clear();
    suppressedMarkerFillScratch_.clear();
    suppressedMarkerFillColorScratch_.clear();
    suppressedMarkerLineScratch_.clear();
    suppressedMarkerLineColorScratch_.clear();

    const size_t previewPointCount =
        guides.Anchors().size() +
        boundaryCandidatePoints.size() +
        (symmetryLinePreselectPoint ? 1u : 0u) +
        (hasStrokeStartPreview ? 1u : 0u) +
        ((hover.hasSegmentHit && !hover.segmentLine) ? 1u : 0u);
    overlayFillScratch_.reserve(previewPointCount * ModelingToolPreview::kCircleSegments * 3u);
    overlayFillColorScratch_.reserve(overlayFillScratch_.capacity());
    overlayLineScratch_.reserve(previewPointCount * ModelingToolPreview::kCircleSegments * 2u);
    overlayLineColorScratch_.reserve(overlayLineScratch_.capacity());
    suppressedMarkerFillScratch_.reserve(
        suppressedPatchCount * ModelingToolPreview::kCircleSegments * 3u);
    suppressedMarkerFillColorScratch_.reserve(suppressedMarkerFillScratch_.capacity());
    suppressedMarkerLineScratch_.reserve(suppressedPatchCount * 4u);
    suppressedMarkerLineColorScratch_.reserve(suppressedMarkerLineScratch_.capacity());

    const CameraBillboardFrame billboard = BuildBillboardFrame(camera);

    auto appendPoint = [&](SurfacePoint point, ModelingToolPreview::PreviewPointState pointState) {
        const Vec3 world = point.world;
        if (!selectionProjector.IsInFront(world))
            return;
        const Vec2 screen = selectionProjector.ToScreen(world);
        if (screen.x < -20.0f || screen.x > viewportWidth + 20.0f ||
            screen.y < -20.0f || screen.y > viewportHeight + 20.0f) {
            return;
        }
        const float radius = WorldRadiusForPixels(
            camera, world, viewportHeight,
            pointState == ModelingToolPreview::PreviewPointState::Free
                ? ModelingToolPreview::kPreviewPointSmallRadius
                : ModelingToolPreview::kPreviewPointRadius);
        AppendPreviewPoint3D(overlayFillScratch_, overlayFillColorScratch_,
                             overlayLineScratch_, overlayLineColorScratch_,
                             world, billboard, radius, pointState);
    };

    auto appendTransientPoint = [&](SurfacePoint point) {
        const Vec3 world = point.world;
        if (!selectionProjector.IsInFront(world))
            return;
        const Vec2 screen = selectionProjector.ToScreen(world);
        if (screen.x < -20.0f || screen.x > viewportWidth + 20.0f ||
            screen.y < -20.0f || screen.y > viewportHeight + 20.0f) {
            return;
        }
        const float radius = WorldRadiusForPixels(
            camera, world, viewportHeight, ModelingToolPreview::kPreviewPointRadius);
        AppendColoredPreviewPoint3D(overlayFillScratch_, overlayFillColorScratch_,
                                    overlayLineScratch_, overlayLineColorScratch_,
                                    world, billboard, radius,
                                    kTransientAnchorFillColor, kTransientAnchorOutlineColor);
    };

    std::unordered_set<int> patchGraphAnchors;
    std::unordered_set<int> smoothOverrideAnchors;
    patchGraphAnchors.reserve(guides.Segments().size() * 2u);
    for (const Segment& seg : guides.Segments()) {
        if (seg.patchGraph) {
            patchGraphAnchors.insert(seg.anchorA);
            patchGraphAnchors.insert(seg.anchorB);
            if (!seg.boundary) {
                if (seg.cornerA == 0)
                    smoothOverrideAnchors.insert(seg.anchorA);
                if (seg.cornerB == 0)
                    smoothOverrideAnchors.insert(seg.anchorB);
            }
        }
    }

    for (const Anchor& anchor : guides.Anchors()) {
        if (anchor.boundary &&
            anchor.id != hover.anchorId &&
            anchor.id != activeAnchorId &&
            !patchGraphAnchors.contains(anchor.id)) {
            continue;
        }
        const SurfacePoint displayPoint =
            ResolveAnchorSurfacePoint(guides.GetMeshingView(), anchor);

        ModelingToolPreview::PreviewPointState pointState =
            ModelingToolPreview::PreviewPointState::Free;
        if (hover.deleteModifier && anchor.id == hover.anchorId) {
            pointState = ModelingToolPreview::PreviewPointState::Invalid;
        } else if (anchor.id == activeAnchorId) {
            pointState = ModelingToolPreview::PreviewPointState::Active;
        } else if (anchor.id == hover.anchorId) {
            pointState = ModelingToolPreview::PreviewPointState::Hovered;
        } else if (anchor.intersection || anchor.snapped) {
            pointState = ModelingToolPreview::PreviewPointState::Welded;
        }

        appendPoint(displayPoint, pointState);
        if (smoothOverrideAnchors.contains(anchor.id) &&
            selectionProjector.IsInFront(displayPoint.world)) {
            const float smoothRingRadius = WorldRadiusForPixels(
                camera, displayPoint.world, viewportHeight,
                ModelingToolPreview::kPreviewPointRadius * 1.65f);
            AppendCircleOutline3D(overlayLineScratch_, overlayLineColorScratch_,
                                  displayPoint.world, billboard, smoothRingRadius,
                                  kSmoothAnchorColor);
        }
    }

    for (const RetopoMeshPole& pole : poles) {
        if (!pole.draggable || pole.patchId < 0)
            continue;
        if (!selectionProjector.IsInFront(pole.world))
            continue;
        const Vec2 screen = selectionProjector.ToScreen(pole.world);
        if (screen.x < -20.0f || screen.x > viewportWidth + 20.0f ||
            screen.y < -20.0f || screen.y > viewportHeight + 20.0f) {
            continue;
        }
        const bool isActivePole =
            pole.draggable && activePolePatchId >= 0 && pole.patchId == activePolePatchId;
        const bool isHoveredPole =
            pole.draggable && hover.polePatchId >= 0 && pole.patchId == hover.polePatchId;
        const float pxRadius = (isActivePole || isHoveredPole) ? 6.8f : 5.2f;
        const float radius = WorldRadiusForPixels(camera, pole.world, viewportHeight, pxRadius);
        const ColorRGBA8 fillColor = pole.valence >= 5 ? kPoleEColor : kPoleNColor;
        AppendColoredPreviewPoint3D(overlayFillScratch_, overlayFillColorScratch_,
                                    overlayLineScratch_, overlayLineColorScratch_,
                                    pole.world, billboard, radius, fillColor, kPoleOutlineColor);
        if (pole.isPinnedTarget || isActivePole || isHoveredPole) {
            AppendCircleOutline3D(overlayLineScratch_, overlayLineColorScratch_,
                                  pole.world, billboard, radius * 1.85f, kPoleTargetRingColor);
        }
    }

    for (const PatchFace& face : activePatchView.faces) {
        if (!face.suppressed)
            continue;
        const std::optional<Vec3> center = PatchFaceCentroid(activePatchView, face);
        if (!center || !selectionProjector.IsInFront(*center))
            continue;
        const Vec2 screen = selectionProjector.ToScreen(*center);
        if (screen.x < -20.0f || screen.x > viewportWidth + 20.0f ||
            screen.y < -20.0f || screen.y > viewportHeight + 20.0f) {
            continue;
        }
        const float radius = WorldRadiusForPixels(camera, *center, viewportHeight, 18.0f);
        const Vec3 markerCenter = *center - billboard.forward * (radius * 0.08f);
        AppendFilledCircle3D(suppressedMarkerFillScratch_, suppressedMarkerFillColorScratch_,
                             markerCenter, billboard, radius * 1.28f,
                             kSuppressedPatchMarkerBackplateColor);
        AppendSuppressedPatchMarker3D(suppressedMarkerLineScratch_,
                                      suppressedMarkerLineColorScratch_,
                                      markerCenter, billboard, radius);
    }

    for (const StrokeMergeIndicator& ind : mergeIndicators) {
        if (ind.kind == StrokeMergeKind::MergeParallelSegment) {
            if (const Segment* seg = guides.FindSegment(ind.targetSegmentId)) {
                for (size_t i = 0; i + 1u < seg->renderPoints.size(); ++i) {
                    overlayLineScratch_.push_back(seg->renderPoints[i]);
                    overlayLineScratch_.push_back(seg->renderPoints[i + 1u]);
                    overlayLineColorScratch_.push_back(kMergeParallelHighlightColor);
                    overlayLineColorScratch_.push_back(kMergeParallelHighlightColor);
                }
            }
        } else {
            overlayLineScratch_.push_back(ind.fromWorld);
            overlayLineScratch_.push_back(ind.targetWorld);
            overlayLineColorScratch_.push_back(kMergeIndicatorLineColor);
            overlayLineColorScratch_.push_back(kMergeIndicatorLineColor);
        }
        if (selectionProjector.IsInFront(ind.targetWorld)) {
            const float radius = WorldRadiusForPixels(
                camera, ind.targetWorld, viewportHeight,
                ModelingToolPreview::kPreviewPointRadius * 1.45f);
            AppendColoredPreviewPoint3D(overlayFillScratch_, overlayFillColorScratch_,
                                        overlayLineScratch_, overlayLineColorScratch_,
                                        ind.targetWorld, billboard, radius,
                                        kMergeIndicatorFillColor, kMergeIndicatorOutlineColor);
        }
    }

    for (Vec3 point : boundaryCandidatePoints) {
        if (!selectionProjector.IsInFront(point))
            continue;
        const Vec2 screen = selectionProjector.ToScreen(point);
        if (screen.x < -20.0f || screen.x > viewportWidth + 20.0f ||
            screen.y < -20.0f || screen.y > viewportHeight + 20.0f) {
            continue;
        }
        const float radius = WorldRadiusForPixels(
            camera, point, viewportHeight, ModelingToolPreview::kPreviewPointRadius);
        AppendColoredPreviewPoint3D(overlayFillScratch_, overlayFillColorScratch_,
                                    overlayLineScratch_, overlayLineColorScratch_,
                                    point, billboard, radius,
                                    kBoundaryCurveHoverColor, kBoundaryCurveColor);
    }

    if (hasStrokeStartPreview) {
        const StrokeSample& start = strokes.Samples().front();
        const bool startHasRealAnchor =
            start.snapAnchor > 0 && guides.FindAnchor(start.snapAnchor);
        if (!startHasRealAnchor && selectionProjector.IsInFront(start.point.world)) {
            const bool snappingToStart =
                !strokes.Samples().empty() &&
                strokes.Samples().back().snapAnchor == kStrokeStartSnapAnchorId;
            appendPoint(start.point,
                        snappingToStart
                            ? ModelingToolPreview::PreviewPointState::Hovered
                            : ModelingToolPreview::PreviewPointState::Active);
        }
    }

    if (hover.hasSegmentHit && !hover.segmentLine) {
        SurfacePoint point;
        point.world = hover.segmentHit.world;
        if (const Segment* segment = guides.FindSegment(hover.segmentHit.segmentId)) {
            point = SampleSegmentSurfacePoint(*segment, hover.segmentHit.segmentT);
            point.world = hover.segmentHit.world;
        }
        appendTransientPoint(point);
    }

    if (symmetryLinePreselectPoint)
        appendTransientPoint(*symmetryLinePreselectPoint);

    if (!overlayFillScratch_.empty()) {
        ModelingToolPreview::SubmitColoredTriangles(
            drawer, kRetopoOverlayChannel,
            overlayFillScratch_, overlayFillColorScratch_, "retopo", clipDepthBias);
    }
    if (!overlayLineScratch_.empty()) {
        ModelingToolPreview::SubmitColoredLines(
            drawer, kRetopoOverlayChannel,
            overlayLineScratch_, overlayLineColorScratch_, 2.0f, "retopo", clipDepthBias);
    }
    if (!suppressedMarkerFillScratch_.empty()) {
        ModelingToolPreview::SubmitColoredTriangles(
            drawer, kRetopoSuppressedPatchMarkerChannel,
            suppressedMarkerFillScratch_, suppressedMarkerFillColorScratch_, "retopo");
    }
    if (!suppressedMarkerLineScratch_.empty()) {
        ModelingToolPreview::SubmitColoredLines(
            drawer, kRetopoSuppressedPatchMarkerChannel,
            suppressedMarkerLineScratch_, suppressedMarkerLineColorScratch_, 2.0f, "retopo");
    }
}

} // namespace clay::retopo
