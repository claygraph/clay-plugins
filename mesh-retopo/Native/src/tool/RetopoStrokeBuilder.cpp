#include "tool/RetopoStrokeBuilder.h"

#include "tool/RetopoConstants.h"
#include "tool/RetopoCurveProcessor.h"
#include "tool/RetopoGeometry.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoGuidePicker.h"
#include "tool/RetopoSurfaceProjector.h"
#include "tool/RetopoSymmetry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace clay::retopo {

namespace {

struct ExistingStrokeSpan {
    int segmentId = -1;
    const Segment* source = nullptr;
    Vec3 worldA;
    Vec3 worldB;
    Vec2 screenA;
    Vec2 screenB;
    float segmentT0 = 0.0f;
    float segmentT1 = 1.0f;
};

struct PendingStrokeIntersection {
    size_t strokeIndex = 0;
    float strokeT = 0.0f;
    int segmentId = -1;
    float segmentT = 0.0f;
    int anchorId = -1;
    int attachmentSample = -1;
    Vec2 screen = {0.0f, 0.0f};
    Vec3 segmentWorld;
    SurfacePoint point;
};

class ScopedTopologyRebuildBatch {
public:
    explicit ScopedTopologyRebuildBatch(RetopoGuideModel& guides)
        : guides_(guides) {
        guides_.BeginTopologyRebuildBatch();
    }

    ~ScopedTopologyRebuildBatch() {
        guides_.EndTopologyRebuildBatch();
    }

    ScopedTopologyRebuildBatch(const ScopedTopologyRebuildBatch&) = delete;
    ScopedTopologyRebuildBatch& operator=(const ScopedTopologyRebuildBatch&) =
        delete;

private:
    RetopoGuideModel& guides_;
};

std::vector<ExistingStrokeSpan> CollectExistingStrokeSpans(
    const RetopoGuideModel& guides,
    const SelectionProjector& selectionProjector) {
    std::vector<ExistingStrokeSpan> existing;
    for (const Segment& segment : guides.Segments()) {
        if (!segment.patchGraph || !SegmentRenderable(segment))
            continue;
        existing.reserve(existing.size() + segment.renderPoints.size());
        const size_t count = segment.renderPoints.size();
        for (size_t i = 0; i + 1u < count; ++i) {
            const Vec3 worldA = segment.renderPoints[i];
            const Vec3 worldB = segment.renderPoints[i + 1u];
            if (!selectionProjector.IsInFront(worldA) ||
                !selectionProjector.IsInFront(worldB)) {
                continue;
            }

            ExistingStrokeSpan span;
            span.segmentId = segment.id;
            span.source = &segment;
            span.worldA = worldA;
            span.worldB = worldB;
            span.screenA = selectionProjector.ToScreen(worldA);
            span.screenB = selectionProjector.ToScreen(worldB);
            span.segmentT0 =
                static_cast<float>(i) / static_cast<float>(count - 1u);
            span.segmentT1 =
                static_cast<float>(i + 1u) / static_cast<float>(count - 1u);
            existing.push_back(span);
        }
    }
    return existing;
}

void SortAndDeduplicateIntersections(
    std::vector<PendingStrokeIntersection>& pending) {
    std::sort(pending.begin(),
              pending.end(),
              [](const PendingStrokeIntersection& a,
                 const PendingStrokeIntersection& b) {
                  if (a.segmentId != b.segmentId)
                      return a.segmentId < b.segmentId;
                  if (a.segmentT != b.segmentT)
                      return a.segmentT < b.segmentT;
                  if (a.strokeIndex != b.strokeIndex)
                      return a.strokeIndex < b.strokeIndex;
                  return a.strokeT < b.strokeT;
              });
    pending.erase(
        std::unique(pending.begin(),
                    pending.end(),
                    [](const PendingStrokeIntersection& a,
                       const PendingStrokeIntersection& b) {
                        return a.segmentId == b.segmentId &&
                               (std::fabs(a.segmentT - b.segmentT) <= 0.003f ||
                                Distance(a.screen, b.screen) <= 1.5f);
                    }),
        pending.end());
}

std::vector<PendingStrokeIntersection> FindStrokeIntersections(
    const std::vector<StrokeSample>& samples,
    const std::vector<ExistingStrokeSpan>& existing,
    const RetopoSurfaceProjector& projector,
    const CameraState& camera,
    const SelectionProjector& selectionProjector) {
    std::vector<PendingStrokeIntersection> pending;
    for (size_t i = 0; i + 1u < samples.size(); ++i) {
        const Vec3 strokeA = samples[i].point.world;
        const Vec3 strokeB = samples[i + 1u].point.world;
        if (!selectionProjector.IsInFront(strokeA) ||
            !selectionProjector.IsInFront(strokeB)) {
            continue;
        }

        const Vec2 screenA = selectionProjector.ToScreen(strokeA);
        const Vec2 screenB = selectionProjector.ToScreen(strokeB);
        for (const ExistingStrokeSpan& span : existing) {
            float strokeT = 0.0f;
            float segmentLocalT = 0.0f;
            if (!IntersectSegments2D(screenA,
                                     screenB,
                                     span.screenA,
                                     span.screenB,
                                     strokeT,
                                     segmentLocalT)) {
                continue;
            }

            if ((strokeT <= kIntersectionEndpointPad && samples[i].snapSegment == span.segmentId) ||
                (strokeT >= 1.0f - kIntersectionEndpointPad && samples[i + 1u].snapSegment == span.segmentId))
                continue;

            PendingStrokeIntersection intersection;
            intersection.strokeIndex = i;
            intersection.strokeT = ScreenSegmentWorldParameter(camera, strokeA, strokeB, strokeT);
            intersection.segmentId = span.segmentId;
            const float segmentWorldT = ScreenSegmentWorldParameter(camera, span.worldA, span.worldB, segmentLocalT);
            intersection.segmentT =
                std::lerp(span.segmentT0, span.segmentT1, segmentWorldT);
            intersection.screen = Lerp(screenA, screenB, strokeT);
            const Vec3 segmentWorld =
                Lerp(span.worldA, span.worldB, segmentWorldT);
            intersection.segmentWorld = segmentWorld;
            SurfacePoint segmentFrame = SampleSegmentRenderPoint(*span.source, intersection.segmentT);
            segmentFrame.world = segmentWorld;
            if (!projector.IsWorldPointVisible(
                    segmentWorld,
                    camera,
                    &segmentFrame)) {
                continue;
            }
            intersection.point =
                LerpSurfacePoint(samples[i].point, samples[i + 1u].point, intersection.strokeT);

            if (std::optional<SurfacePoint> projected =
                    projector.PickSurface(
                        projector.ToViewportScreen(intersection.screen))) {
                intersection.point = *projected;
            }

            pending.push_back(intersection);
        }
    }

    SortAndDeduplicateIntersections(pending);
    return pending;
}

void RemoveTerminalAnchorSnapCrossings(
    const std::vector<StrokeSample>& samples,
    std::vector<PendingStrokeIntersection>& pending,
    const RetopoGuideModel& guides,
    const SelectionProjector& projector,
    float snapPixels) {
    auto remove = [&](bool start) {
        const auto& sample = start ? samples.front() : samples.back();
        if (sample.snapAnchor < 0) return;
        const auto* anchor = guides.FindAnchor(sample.snapAnchor);
        if (!anchor) return;
        const Vec2 center = projector.ToScreen(anchor->point.world);
        const size_t lastSpan = samples.size() - 2;
        size_t limit = start ? 0 : lastSpan;
        if (start) {
            while (limit < lastSpan && Distance(samples[limit + 1].screen, center) <= snapPixels) ++limit;
        } else {
            while (limit > 0 && Distance(samples[limit].screen, center) <= snapPixels) --limit;
        }
        std::erase_if(pending, [&](const auto& crossing) {
            if ((start ? crossing.strokeIndex > limit : crossing.strokeIndex < limit) ||
                Distance(crossing.screen, center) > snapPixels) return false;
            const auto* segment = guides.FindSegment(crossing.segmentId);
            return segment && (segment->anchorA == anchor->id || segment->anchorB == anchor->id);
        });
    };
    remove(true);
    remove(false);
}

void TrimTerminalSnapExcursions(std::vector<StrokeSample>& samples,
                                std::vector<PendingStrokeIntersection>& pending,
                                float snapPixels) {
    const size_t lastSpan = samples.size() - 2u;
    size_t startLimit = 0u, endLimit = lastSpan;
    while (startLimit < lastSpan && Distance(samples[startLimit + 1u].screen, samples.front().screen) <= snapPixels)
        ++startLimit;
    while (endLimit > 0u && Distance(samples[endLimit].screen, samples.back().screen) <= snapPixels)
        --endLimit;
    std::optional<PendingStrokeIntersection> departure, arrival;
    auto coordinate = [](const auto& crossing) { return std::pair{crossing.strokeIndex, crossing.strokeT}; };
    for (const auto& crossing : pending) {
        if (samples.front().snapSegment >= 0 && crossing.strokeIndex <= startLimit &&
            crossing.segmentId == samples.front().snapSegment &&
            Distance(crossing.screen, samples.front().screen) <= snapPixels &&
            (!departure || coordinate(crossing) > coordinate(*departure)))
            departure = crossing;
        if (samples.back().snapSegment >= 0 && crossing.strokeIndex >= endLimit &&
            crossing.segmentId == samples.back().snapSegment &&
            Distance(crossing.screen, samples.back().screen) <= snapPixels &&
            (!arrival || coordinate(crossing) < coordinate(*arrival)))
            arrival = crossing;
    }
    if (!departure && !arrival) return;
    const size_t first = departure ? departure->strokeIndex : 0u;
    const size_t last = arrival ? arrival->strokeIndex : lastSpan;
    if (first > last || (first == last && departure && arrival && departure->strokeT >= arrival->strokeT)) {
        samples.clear();
        pending.clear();
        return;
    }
    auto apply = [](StrokeSample sample, const PendingStrokeIntersection& crossing) {
        sample.point = crossing.point;
        sample.point.world = crossing.segmentWorld;
        sample.screen = crossing.screen;
        sample.snapSegmentT = crossing.segmentT;
        return sample;
    };
    std::vector<StrokeSample> trimmed;
    trimmed.reserve(last - first + 2u);
    trimmed.push_back(departure ? apply(samples.front(), *departure) : samples.front());
    for (size_t i = first + 1u; i <= last; ++i) trimmed.push_back(samples[i]);
    trimmed.push_back(arrival ? apply(samples.back(), *arrival) : samples.back());
    samples = std::move(trimmed);
    std::erase_if(pending, [&](const auto& crossing) {
        return crossing.strokeIndex < first || crossing.strokeIndex > last ||
            (departure && coordinate(crossing) <= coordinate(*departure)) ||
            (arrival && coordinate(crossing) >= coordinate(*arrival));
    });
    for (auto& crossing : pending) crossing.strokeIndex -= first;
}

void SplitExistingSegmentsAtIntersections(
    std::vector<PendingStrokeIntersection>& pending,
    RetopoGuideModel& guides) {
    std::vector<size_t> splitOrder;
    splitOrder.reserve(pending.size());
    for (size_t i = 0; i < pending.size(); ++i)
        splitOrder.push_back(i);
    std::sort(splitOrder.begin(), splitOrder.end(), [&](size_t a, size_t b) {
        const PendingStrokeIntersection& pa = pending[a];
        const PendingStrokeIntersection& pb = pending[b];
        if (pa.segmentId != pb.segmentId)
            return pa.segmentId < pb.segmentId;
        return pa.segmentT > pb.segmentT;
    });

    int currentSegmentId = -1;
    float currentSegmentMaxT = 1.0f;
    float originalRenderIntervals = 0.0f;
    for (size_t pendingIndex : splitOrder) {
        PendingStrokeIntersection& intersection = pending[pendingIndex];
        if (intersection.segmentId != currentSegmentId) {
            currentSegmentId = intersection.segmentId;
            currentSegmentMaxT = 1.0f;
            const Segment* original = guides.FindSegment(currentSegmentId);
            originalRenderIntervals = original && !original->boundary && original->renderPoints.size() >= 2u
                ? static_cast<float>(original->renderPoints.size() - 1u) : 0.0f;
        }

        const float originalT = RetopoClamp01(intersection.segmentT);
        float relativeT = currentSegmentMaxT > 1.0e-5f
            ? RetopoClamp01(originalT / currentSegmentMaxT) : 0.0f;
        if (originalRenderIntervals > 0.0f && originalT < currentSegmentMaxT) {
            const Segment* prefix = guides.FindSegment(currentSegmentId);
            const float coordinate = originalT * originalRenderIntervals;
            const float end = currentSegmentMaxT * originalRenderIntervals;
            const float index = std::floor(coordinate);
            float fraction = coordinate - index;
            if (index == std::floor(end) && end > index)
                fraction /= end - index;
            if (prefix && prefix->renderPoints.size() >= 2u)
                relativeT = RetopoClamp01((index + fraction) /
                    static_cast<float>(prefix->renderPoints.size() - 1u));
        }
        SurfacePoint splitPoint = intersection.point;
        splitPoint.world = intersection.segmentWorld;
        intersection.anchorId =
            guides.SplitSegmentAtPoint(intersection.segmentId,
                                       splitPoint,
                                       relativeT,
                                       true);
        if (const Anchor* anchor = guides.FindAnchor(intersection.anchorId))
            intersection.point = anchor->point;
        if (relativeT > 0.0f && relativeT < 1.0f)
            currentSegmentMaxT = std::min(currentSegmentMaxT, originalT);
    }
}

void InsertIntersectionSamples(std::vector<StrokeSample>& samples,
                               std::vector<PendingStrokeIntersection> pending) {
    std::sort(pending.begin(),
              pending.end(),
              [](const PendingStrokeIntersection& a,
                 const PendingStrokeIntersection& b) {
                  if (a.strokeIndex != b.strokeIndex)
                      return a.strokeIndex < b.strokeIndex;
                  return a.strokeT < b.strokeT;
              });

    std::vector<StrokeSample> withIntersections;
    withIntersections.reserve(samples.size() + pending.size());
    size_t pendingIndex = 0;
    for (size_t i = 0; i + 1u < samples.size(); ++i) {
        withIntersections.push_back(samples[i]);
        while (pendingIndex < pending.size() &&
               pending[pendingIndex].strokeIndex == i) {
            PendingStrokeIntersection& intersection = pending[pendingIndex];
            if (intersection.anchorId >= 0) {
                StrokeSample sample;
                sample.point = intersection.point;
                sample.screen = intersection.screen;
                sample.snapAnchor = intersection.anchorId;
                sample.intersection = true;
                withIntersections.push_back(sample);
            }
            ++pendingIndex;
        }
    }
    withIntersections.push_back(samples.back());
    samples = std::move(withIntersections);
}

bool CompatibleMergeSurface(const SurfacePoint& a, const SurfacePoint& b) {
    if (!a.objectId.empty() && !b.objectId.empty() && a.objectId != b.objectId)
        return false;
    if (a.hasNormal && b.hasNormal && a.normal.Dot(b.normal) < 0.25f)
        return false;
    return true;
}

std::vector<StrokeMergeIndicator> DetectStrokeMergeIndicators(
    const std::vector<StrokeSample>& samples,
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const RetopoGuidePicker& picker,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    const RetopoSettings& settings) {
    std::vector<StrokeMergeIndicator> indicators;
    if (samples.size() < 2u)
        return indicators;

    const float nearMissPx = std::max(settings.snapPixels * 1.15f, 18.0f);
    SelectionProjector selectionProjector(camera,
                                          std::max(1, viewportWidth),
                                          std::max(1, viewportHeight));

    if (selectionProjector.IsInFront(samples.front().point.world)) {
        const Vec2 startScreen = selectionProjector.ToScreen(samples.front().point.world);
        const float anchorRadius = RetopoGuidePicker::AnchorRadiusPixels(settings.snapPixels);
        float maxDist = 0.0f;
        for (const StrokeSample& s : samples) {
            if (selectionProjector.IsInFront(s.point.world))
                maxDist = std::max(maxDist, Distance(startScreen, selectionProjector.ToScreen(s.point.world)));
        }
        if (maxDist <= anchorRadius)
            return indicators;
    }

    // 1. Check for parallel sloppy double-stroke over an existing non-boundary segment.
    if (samples.size() >= 2u && !guides.Segments().empty()) {
        std::vector<Vec3> strokePolyline;
        strokePolyline.reserve(samples.size());
        for (const StrokeSample& s : samples)
            strokePolyline.push_back(s.point.world);
        constexpr int kParallelProbeCount = 9;
        std::vector<Vec3> probes;
        probes.reserve(kParallelProbeCount);
        for (int p = 0; p < kParallelProbeCount; ++p) {
            const float u = static_cast<float>(p) / static_cast<float>(kParallelProbeCount - 1);
            probes.push_back(SamplePolylinePoint(strokePolyline, u));
        }
        const float parallelPx = std::min(settings.snapPixels * 0.55f, 12.0f);
        const float parallelWorld = std::max(settings.sampleSpacing * 0.6f, 0.01f);
        const float parallelWorldSq = parallelWorld * parallelWorld;
        for (const Segment& seg : guides.Segments()) {
            if (seg.boundary || seg.closed || !seg.patchGraph || seg.renderPoints.size() < 2u)
                continue;
            const SurfacePoint segMidFrame = SampleSurfaceControlFrame(seg.controls, 0.5f);
            if (!CompatibleMergeSurface(samples[samples.size() / 2u].point, segMidFrame))
                continue;
            size_t closeCount = 0;
            float minT = 1.0f;
            float maxT = 0.0f;
            for (const Vec3& probeWorld : probes) {
                if (!selectionProjector.IsInFront(probeWorld))
                    continue;
                const Vec2 sScreen = selectionProjector.ToScreen(probeWorld);
                float bestPx = std::numeric_limits<float>::max();
                float bestWorldSq = std::numeric_limits<float>::max();
                float bestT = 0.0f;
                const size_t segCount = seg.renderPoints.size();
                for (size_t i = 0; i + 1u < segCount; ++i) {
                    if (!selectionProjector.IsInFront(seg.renderPoints[i]) ||
                        !selectionProjector.IsInFront(seg.renderPoints[i + 1u])) {
                        continue;
                    }
                    const Vec2 a = selectionProjector.ToScreen(seg.renderPoints[i]);
                    const Vec2 b = selectionProjector.ToScreen(seg.renderPoints[i + 1u]);
                    float localT = 0.0f;
                    const float px = DistancePointSegment2D(sScreen, a, b, &localT);
                    if (px < bestPx) {
                        bestPx = px;
                        const Vec3 w = Lerp(seg.renderPoints[i], seg.renderPoints[i + 1u], localT);
                        bestWorldSq = DistanceSq(probeWorld, w);
                        bestT = (static_cast<float>(i) + localT) / static_cast<float>(segCount - 1u);
                    }
                }
                if (bestPx <= parallelPx && bestWorldSq <= parallelWorldSq) {
                    ++closeCount;
                    minT = std::min(minT, bestT);
                    maxT = std::max(maxT, bestT);
                }
            }
            if (closeCount * 100u >= probes.size() * 85u && (maxT - minT) >= 0.70f) {
                StrokeMergeIndicator ind;
                ind.kind = StrokeMergeKind::MergeParallelSegment;
                ind.fromWorld = probes[probes.size() / 2u];
                ind.targetWorld = SamplePolylinePoint(seg.renderPoints, 0.5f);
                ind.targetSegmentId = seg.id;
                ind.targetSegmentT = 0.5f;
                indicators.push_back(std::move(ind));
                return indicators;
            }
        }
    }

    // 2. Check start/end near-miss snapping to existing visible anchors or segments.
    auto checkEndpoint = [&](const StrokeSample& endpoint, bool isStart) {
        if (endpoint.snapAnchor >= 0 || endpoint.snapSegment >= 0 || endpoint.symmetryLine)
            return;
        if (!selectionProjector.IsInFront(endpoint.point.world))
            return;
        const Vec2 screen = selectionProjector.ToScreen(endpoint.point.world);

        const int anchorId = picker.PickAnchor(guides,
                                               projector,
                                               screen,
                                               camera,
                                               viewportWidth,
                                               viewportHeight,
                                               nearMissPx);
        if (anchorId >= 0) {
            if (const Anchor* anchor = guides.FindAnchor(anchorId)) {
                if (CompatibleMergeSurface(endpoint.point, anchor->point)) {
                    StrokeMergeIndicator ind;
                    ind.kind = StrokeMergeKind::SnapEndpointToAnchor;
                    ind.isStartEndpoint = isStart;
                    ind.fromWorld = endpoint.point.world;
                    ind.targetWorld = anchor->point.world;
                    ind.targetPoint = anchor->point;
                    ind.targetAnchorId = anchorId;
                    indicators.push_back(std::move(ind));
                    return;
                }
            }
        }

        const std::optional<SegmentHit> hit = picker.PickSegment(guides,
                                                                 projector,
                                                                 screen,
                                                                 camera,
                                                                 viewportWidth,
                                                                 viewportHeight,
                                                                 nearMissPx,
                                                                 true);
        if (hit) {
            if (const Segment* seg = guides.FindSegment(hit->segmentId)) {
                SurfacePoint targetPt = SampleSurfaceControlFrame(seg->controls, hit->segmentT);
                targetPt.world = hit->world;
                if (CompatibleMergeSurface(endpoint.point, targetPt)) {
                    StrokeMergeIndicator ind;
                    ind.kind = StrokeMergeKind::CloseNearMissTJunction;
                    ind.isStartEndpoint = isStart;
                    ind.fromWorld = endpoint.point.world;
                    ind.targetWorld = hit->world;
                    ind.targetPoint = targetPt;
                    ind.targetSegmentId = hit->segmentId;
                    ind.targetSegmentT = hit->segmentT;
                    indicators.push_back(std::move(ind));
                    return;
                }
            }
        }
    };

    checkEndpoint(samples.front(), true);
    checkEndpoint(samples.back(), false);

    // 3. Check self-loop closure when the stroke end returns near its own start.
    const bool endHasIndicator = std::any_of(indicators.begin(), indicators.end(),
                                             [](const StrokeMergeIndicator& i) { return !i.isStartEndpoint; });
    if (!endHasIndicator && samples.size() >= 6u &&
        samples.back().snapAnchor < 0 && samples.back().snapSegment < 0 &&
        !samples.back().symmetryLine &&
        selectionProjector.IsInFront(samples.front().point.world) &&
        selectionProjector.IsInFront(samples.back().point.world)) {
        const Vec2 startScreen = selectionProjector.ToScreen(samples.front().point.world);
        const Vec2 endScreen = selectionProjector.ToScreen(samples.back().point.world);
        float travelPx = 0.0f;
        Vec2 prev = startScreen;
        for (size_t i = 1u; i < samples.size(); ++i) {
            if (!selectionProjector.IsInFront(samples[i].point.world))
                continue;
            const Vec2 cur = selectionProjector.ToScreen(samples[i].point.world);
            travelPx += Distance(prev, cur);
            prev = cur;
        }
        const float closePx = std::max(settings.snapPixels, 18.0f);
        if (travelPx > closePx * 3.0f && Distance(endScreen, startScreen) <= closePx &&
            CompatibleMergeSurface(samples.back().point, samples.front().point)) {
            StrokeMergeIndicator ind;
            ind.kind = StrokeMergeKind::CloseSelfLoop;
            ind.isStartEndpoint = false;
            ind.fromWorld = samples.back().point.world;
            ind.targetWorld = samples.front().point.world;
            ind.targetPoint = samples.front().point;
            ind.targetAnchorId = samples.front().snapAnchor >= 0
                                     ? samples.front().snapAnchor
                                     : kStrokeStartSnapAnchorId;
            indicators.push_back(std::move(ind));
        }
    }

    return indicators;
}

} // namespace

RetopoStrokeBuilder::RetopoStrokeBuilder(const RetopoSettings& settings)
    : settings_(settings) {}

void RetopoStrokeBuilder::Clear() {
    stroke_.clear();
    drawStartScreen_ = {0.0f, 0.0f};
    drawMoved_ = false;
    ++strokeVersion_;
    previewCachePoints_.clear();
}

void RetopoStrokeBuilder::Begin(Vec2 localStart) {
    stroke_.clear();
    drawStartScreen_ = localStart;
    drawMoved_ = false;
    ++strokeVersion_;
    previewCachePoints_.clear();
}

void RetopoStrokeBuilder::MarkMove(Vec2 local) {
    if (Distance(local, drawStartScreen_) > kClickMovementPixels)
        drawMoved_ = true;
}

bool RetopoStrokeBuilder::AppendSample(
    Vec2 screen,
    bool force,
    bool allowSegmentSnap,
    RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const RetopoGuidePicker& picker,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    const RetopoSymmetrySettings* symmetry) {
    const Vec2 local = projector.ToViewportLocal(screen);

    StrokeSample sample;
    sample.screen = local;

    auto canSnapToStrokeStart = [&]() {
        if (stroke_.size() < 4u)
            return false;
        const StrokeSample& first = stroke_.front();
        if (Distance(local, first.screen) > settings_.snapPixels)
            return false;
        if (!projector.IsWorldPointVisible(first.point.world, camera))
            return false;

        const float minLoopScreenDistance =
            std::max(settings_.snapPixels * 2.0f,
                     settings_.drawFilterPixels * 4.0f);
        for (const StrokeSample& existing : stroke_) {
            if (Distance(existing.screen, first.screen) >= minLoopScreenDistance)
                return true;
        }
        return false;
    };

    const int anchorId =
        picker.PickAnchor(guides,
                          projector,
                          local,
                          camera,
                          viewportWidth,
                          viewportHeight,
                          picker.AnchorRadiusPixels(settings_.snapPixels),
                          true);
    if (anchorId >= 0) {
        if (const Anchor* anchor = guides.FindAnchor(anchorId)) {
            sample.snapAnchor = anchorId;
            sample.point = anchor->point;
            SelectionProjector selectionProjector(camera, viewportWidth, viewportHeight);
            sample.screen = selectionProjector.ToScreen(anchor->point.world);
        }
    } else if (canSnapToStrokeStart()) {
        sample.snapAnchor = kStrokeStartSnapAnchorId;
        sample.point = stroke_.front().point;
        sample.screen = stroke_.front().screen;
    } else if (allowSegmentSnap) {
        const std::optional<SegmentHit> segmentHit =
            picker.PickSegment(guides,
                               projector,
                               local,
                               camera,
                               viewportWidth,
                               viewportHeight,
                               settings_.snapPixels,
                               true);
        if (segmentHit) {
            sample.snapSegment = segmentHit->segmentId;
            sample.snapSegmentT = segmentHit->segmentT;
            if (const Segment* segment = guides.FindSegment(segmentHit->segmentId)) {
                sample.point =
                    SampleSegmentRenderPoint(*segment, segmentHit->segmentT);
                sample.point.world = segmentHit->world;
                if (!segment->boundary) {
                    const auto visible = projector.PickSurface(
                        projector.ToViewportScreen(segmentHit->screen));
                    if (visible && (sample.point.objectId.empty() ||
                                    visible->objectId == sample.point.objectId)) {
                        sample.point.normal = visible->normal;
                        sample.point.hasNormal = visible->hasNormal;
                        sample.point.objectId = visible->objectId;
                        sample.point.faceId = visible->faceId;
                    }
                }
            } else {
                sample.point.world = segmentHit->world;
                sample.point.hasNormal = false;
            }
        }
    }

    if (sample.snapAnchor < 0 && sample.snapSegment < 0) {
        std::optional<SurfacePoint> surface = projector.PickSurface(screen);
        if (!surface)
            return false;
        sample.point = *surface;
    }

    if (symmetry && symmetry->enabled) {
        const float tolerance =
            RetopoSymmetryWorldSnapTolerance(camera,
                                             sample.point.world,
                                             viewportHeight,
                                             settings_.snapPixels,
                                             settings_.sampleSpacing);
        ConstrainStrokeSampleToRetopoSymmetry(*symmetry,
                                              tolerance,
                                              camera,
                                              viewportWidth,
                                              viewportHeight,
                                              sample);
    }

    if (!force && !stroke_.empty()) {
        const StrokeSample& last = stroke_.back();
        if (sample.snapAnchor >= 0 && sample.snapAnchor == last.snapAnchor)
            return false;
        if (sample.snapSegment >= 0 && sample.snapSegment == last.snapSegment &&
            std::fabs(sample.snapSegmentT - last.snapSegmentT) <= 0.08f) {
            stroke_.back() = sample;
            return false;
        }

        const float minWorld = std::max(settings_.sampleSpacing * 0.25f, 0.001f);
        const float minScreen = std::max(1.0f, settings_.drawFilterPixels);
        const bool sameSnap =
            sample.snapAnchor == last.snapAnchor &&
            sample.snapSegment == last.snapSegment &&
            sample.snapAnchor < 0 &&
            sample.snapSegment < 0;
        if (sameSnap &&
            Distance(sample.point.world, last.point.world) < minWorld &&
            Distance(sample.screen, last.screen) < minScreen) {
            return false;
        }
    }

    stroke_.push_back(sample);
    ++strokeVersion_;
    return true;
}

bool RetopoStrokeBuilder::TryInsertAnchorFromClick(Vec2 localScreen,
                                                   RetopoGuideModel& guides) {
    if (drawMoved_ || stroke_.empty())
        return false;
    if (Distance(localScreen, drawStartScreen_) > kClickMovementPixels)
        return false;

    const StrokeSample& sample = stroke_.front();
    if (sample.snapSegment < 0 || sample.snapAnchor >= 0)
        return false;

    const int anchorId = guides.SplitSegmentAtPoint(sample.snapSegment,
                                                    sample.point,
                                                    sample.snapSegmentT,
                                                    false);
    stroke_.clear();
    return anchorId >= 0;
}

bool RetopoStrokeBuilder::Finalize(RetopoGuideModel& guides,
                                   const RetopoSurfaceProjector& projector,
                                   const CameraState& camera,
                                   int viewportWidth,
                                   int viewportHeight) {
    if (stroke_.size() < 2u) {
        stroke_.clear();
        return true;
    }

    const auto before = guides.CaptureSnapshot();
    ScopedTopologyRebuildBatch topologyBatch(guides);
    std::vector<StrokeSample> samples =
        PrepareStrokeSamples(stroke_,
                             projector,
                             camera,
                             viewportWidth,
                             viewportHeight,
                             true);
    if (samples.size() >= 2u) {
        bool mergedIntoExisting = false;
        if (!ApplySloppyStrokeRepair(samples,
                                     guides,
                                     projector,
                                     camera,
                                     viewportWidth,
                                     viewportHeight,
                                     mergedIntoExisting)) {
            guides.RestoreSnapshot(before);
            stroke_.clear();
            ++strokeVersion_;
            previewCachePoints_.clear();
            return false;
        }
        if (!mergedIntoExisting) {
            SplitSelfIntersections(samples, camera, viewportWidth, viewportHeight);
            if (!InsertStrokeIntersections(samples, guides, projector, camera, viewportWidth, viewportHeight) ||
                !BuildStrokeSegments(samples, guides)) {
                guides.RestoreSnapshot(before);
                stroke_.clear();
                ++strokeVersion_;
                previewCachePoints_.clear();
                return false;
            }
        }
    }
    stroke_.clear();
    ++strokeVersion_;
    previewCachePoints_.clear();
    return true;
}

std::vector<StrokeMergeIndicator> RetopoStrokeBuilder::ComputeMergeIndicators(
    const RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const RetopoGuidePicker& picker,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight) const {
    if (stroke_.size() < 2u)
        return {};
    return DetectStrokeMergeIndicators(stroke_,
                                       guides,
                                       projector,
                                       picker,
                                       camera,
                                       viewportWidth,
                                       viewportHeight,
                                       settings_);
}

bool RetopoStrokeBuilder::ApplySloppyStrokeRepair(
    std::vector<StrokeSample>& samples,
    RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    bool& mergedIntoExisting) const {
    mergedIntoExisting = false;
    if (samples.size() < 2u)
        return true;

    RetopoGuidePicker picker;
    const std::vector<StrokeMergeIndicator> indicators =
        DetectStrokeMergeIndicators(samples,
                                    guides,
                                    projector,
                                    picker,
                                    camera,
                                    viewportWidth,
                                    viewportHeight,
                                    settings_);
    if (indicators.empty())
        return true;

    for (const StrokeMergeIndicator& ind : indicators) {
        if (ind.kind == StrokeMergeKind::MergeParallelSegment) {
            if (Segment* existing = guides.FindSegment(ind.targetSegmentId)) {
                if (!existing->boundary && !existing->closed) {
                    const Anchor* anchorA = guides.FindAnchor(existing->anchorA);
                    const Anchor* anchorB = guides.FindAnchor(existing->anchorB);
                    if (anchorA && anchorB) {
                        const bool forward =
                            DistanceSq(samples.front().point.world, anchorA->point.world) +
                                DistanceSq(samples.back().point.world, anchorB->point.world) <=
                            DistanceSq(samples.front().point.world, anchorB->point.world) +
                                DistanceSq(samples.back().point.world, anchorA->point.world);
                        std::vector<SurfacePoint> newControls;
                        newControls.reserve(samples.size());
                        if (forward) {
                            for (const StrokeSample& s : samples)
                                newControls.push_back(s.point);
                        } else {
                            for (auto it = samples.rbegin(); it != samples.rend(); ++it)
                                newControls.push_back(it->point);
                        }
                        newControls.front() = anchorA->point;
                        newControls.back() = anchorB->point;
                        existing->controls = std::move(newControls);
                        guides.RebuildSegment(*existing);
                        mergedIntoExisting = true;
                        return true;
                    }
                }
            }
        }
    }

    for (const StrokeMergeIndicator& ind : indicators) {
        StrokeSample& endpoint = ind.isStartEndpoint ? samples.front() : samples.back();
        if (ind.kind == StrokeMergeKind::SnapEndpointToAnchor) {
            endpoint.snapAnchor = ind.targetAnchorId;
            endpoint.snapSegment = -1;
            endpoint.point = ind.targetPoint;
        } else if (ind.kind == StrokeMergeKind::CloseNearMissTJunction) {
            endpoint.snapSegment = ind.targetSegmentId;
            endpoint.snapSegmentT = ind.targetSegmentT;
            endpoint.point = ind.targetPoint;
        } else if (ind.kind == StrokeMergeKind::CloseSelfLoop) {
            endpoint.snapAnchor = ind.targetAnchorId;
            endpoint.snapSegment = -1;
            endpoint.point = samples.front().point;
        }
    }
    return true;
}

void RetopoStrokeBuilder::SplitSelfIntersections(
    std::vector<StrokeSample>& samples,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight) const {
    if (samples.size() < 6u)
        return;
    SelectionProjector selectionProjector(camera,
                                          std::max(1, viewportWidth),
                                          std::max(1, viewportHeight));
    const float minSpacing = std::max(settings_.sampleSpacing * 1.5f, 0.005f);
    std::vector<Vec2> screen(samples.size());
    std::vector<bool> inFront(samples.size(), false);
    for (size_t i = 0; i < samples.size(); ++i) {
        inFront[i] = selectionProjector.IsInFront(samples[i].point.world);
        if (inFront[i])
            screen[i] = selectionProjector.ToScreen(samples[i].point.world);
    }

    for (size_t i = 0; i + 4u < samples.size(); ++i) {
        if (!inFront[i] || !inFront[i + 1u])
            continue;
        for (size_t j = i + 3u; j + 1u < samples.size(); ++j) {
            if (i == 0u && j + 2u >= samples.size())
                continue;
            if (!inFront[j] || !inFront[j + 1u])
                continue;
            float tA = 0.0f;
            float tB = 0.0f;
            if (!IntersectSegments2D(screen[i], screen[i + 1u], screen[j], screen[j + 1u], tA, tB))
                continue;
            if (tA <= 0.05f || tA >= 0.95f || tB <= 0.05f || tB >= 0.95f)
                continue;
            const Vec3 pA = Lerp(samples[i].point.world, samples[i + 1u].point.world, tA);
            const Vec3 pB = Lerp(samples[j].point.world, samples[j + 1u].point.world, tB);
            if (Distance(pA, pB) > minSpacing * 4.0f)
                continue;
            if (!CompatibleMergeSurface(samples[i].point, samples[j].point))
                continue;
            samples[i + 1u].intersection = true;
            samples[j].intersection = true;
            return;
        }
    }
}

std::vector<Vec3> RetopoStrokeBuilder::BuildPreviewRenderPoints(
    const RetopoSurfaceProjector& projector,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight) const {
    if (stroke_.size() < 2u)
        return {};
    if (previewCacheVersion_ == strokeVersion_ && !previewCachePoints_.empty())
        return previewCachePoints_;

    std::vector<StrokeSample> previewSamples =
        PrepareStrokeSamples(stroke_,
                             projector,
                             camera,
                             viewportWidth,
                             viewportHeight,
                             false);

    std::vector<SurfacePoint> controls;
    controls.reserve(previewSamples.size());
    for (const StrokeSample& sample : previewSamples)
        controls.push_back(sample.point);

    previewCachePoints_ = RetopoCurveProcessor::BuildSmoothedRenderPoints(controls, settings_);
    previewCacheVersion_ = strokeVersion_;
    return previewCachePoints_;
}

std::vector<StrokeSample> RetopoStrokeBuilder::PrepareStrokeSamples(
    const std::vector<StrokeSample>& samples,
    const RetopoSurfaceProjector& projector,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    bool reprojectToSurface) const {
    std::vector<StrokeSample> result = CoalesceStrokeSnapRuns(samples);
    result = CollapseRetopoSymmetryLineRuns(
        result,
        std::max(settings_.sampleSpacing * 0.5f, 0.002f));
    result = SmoothStrokeSamples(result,
                                 projector,
                                 camera,
                                 viewportWidth,
                                 viewportHeight,
                                 reprojectToSurface);
    result = SimplifyStrokeSamples(result);
    result = CollapseRetopoSymmetryLineRuns(
        result,
        std::max(settings_.sampleSpacing * 0.5f, 0.002f));
    return CoalesceStrokeSnapRuns(result);
}

std::vector<StrokeSample> RetopoStrokeBuilder::CoalesceStrokeSnapRuns(
    const std::vector<StrokeSample>& samples) const {
    if (samples.size() < 2u)
        return samples;

    auto sameSnapTarget = [](const StrokeSample& a, const StrokeSample& b) {
        return (a.snapAnchor >= 0 && a.snapAnchor == b.snapAnchor) ||
               (a.snapSegment >= 0 && a.snapSegment == b.snapSegment);
    };

    std::vector<StrokeSample> result;
    result.reserve(samples.size());
    size_t i = 0;
    while (i < samples.size()) {
        if (!StrokeSampleIsPinned(samples[i])) {
            result.push_back(samples[i]);
            ++i;
            continue;
        }

        const size_t runStart = i;
        size_t runEnd = i + 1u;
        while (runEnd < samples.size() &&
               StrokeSampleIsPinned(samples[runEnd]) &&
               sameSnapTarget(samples[runStart], samples[runEnd])) {
            ++runEnd;
        }

        size_t chosen = runEnd - 1u;
        if (runEnd == samples.size()) {
            chosen = runEnd - 1u;
        } else if (runStart != 0u) {
            chosen = runStart + (runEnd - runStart) / 2u;
        }
        result.push_back(samples[chosen]);
        i = runEnd;
    }

    return result;
}

std::vector<StrokeSample> RetopoStrokeBuilder::SmoothStrokeSamples(
    const std::vector<StrokeSample>& samples,
    const RetopoSurfaceProjector& projector,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight,
    bool reprojectToSurface) const {
    if (samples.size() < 3u ||
        settings_.strokeSmoothIterations <= 0 ||
        settings_.strokeSmoothStrength <= 0.0f) {
        return samples;
    }

    std::vector<StrokeSample> current = samples;
    std::vector<StrokeSample> next = samples;
    const float strength = settings_.strokeSmoothStrength;
    SelectionProjector selectionProjector(camera, viewportWidth, viewportHeight);
    const float maxDeviationPixels = std::clamp(settings_.drawFilterPixels * 0.5f, 0.5f, 2.0f);
    for (int pass = 0; pass < settings_.strokeSmoothIterations; ++pass) {
        next = current;
        for (size_t i = 1u; i + 1u < current.size(); ++i) {
            if (StrokeSampleIsPinned(current[i]))
                continue;

            const Vec3 neighborAverage =
                (current[i - 1u].point.world +
                 current[i + 1u].point.world) * 0.5f;
            SurfacePoint moved = current[i].point;
            moved.world = Lerp(current[i].point.world,
                                     neighborAverage,
                                     strength);
            if (selectionProjector.IsInFront(moved.world)) {
                const float deviation = Distance(selectionProjector.ToScreen(moved.world), samples[i].screen);
                if (deviation > maxDeviationPixels)
                    moved.world = Lerp(samples[i].point.world, moved.world, maxDeviationPixels / deviation);
            }
            if (!selectionProjector.IsInFront(moved.world))
                continue;
            const Vec2 local = selectionProjector.ToScreen(moved.world);
            if (reprojectToSurface) {
                const auto projected = projector.PickSurface(projector.ToViewportScreen(local));
                if (!projected || projected->objectId != samples[i].point.objectId)
                    continue;
                moved = *projected;
            }
            if (!selectionProjector.IsInFront(moved.world) ||
                Distance(selectionProjector.ToScreen(moved.world), samples[i].screen) > maxDeviationPixels + 1e-3f)
                continue;
            next[i].point = moved;
        }
        current.swap(next);
    }

    for (StrokeSample& sample : current) {
        if (selectionProjector.IsInFront(sample.point.world))
            sample.screen = selectionProjector.ToScreen(sample.point.world);
    }
    return current;
}

std::vector<StrokeSample> RetopoStrokeBuilder::SimplifyStrokeSamples(
    const std::vector<StrokeSample>& samples) const {
    if (samples.size() <= 2u)
        return samples;

    const float tolerance = std::clamp(settings_.simplifyToleranceScale * 0.5f, 0.0f, 2.0f);
    std::vector<uint8_t> keep(samples.size(), 0);
    keep.front() = 1;
    keep.back() = 1;
    for (size_t i = 1u; i + 1u < samples.size(); ++i) {
        if (StrokeSampleIsPinned(samples[i]))
            keep[i] = 1;
    }

    struct Range {
        size_t first = 0;
        size_t last = 0;
    };
    std::vector<Range> stack;
    size_t first = 0;
    for (size_t i = 1; i < samples.size(); ++i) {
        if (keep[i]) {
            stack.push_back({first, i});
            first = i;
        }
    }
    while (!stack.empty()) {
        const Range range = stack.back();
        stack.pop_back();
        if (range.last <= range.first + 1u)
            continue;

        float bestDistance = tolerance;
        size_t bestIndex = range.first;
        const auto& a = samples[range.first];
        const auto& b = samples[range.last];
        for (size_t i = range.first + 1u; i < range.last; ++i) {
            const float worldPerPixel = Distance(samples[i - 1].point.world, samples[i + 1].point.world) /
                std::max(Distance(samples[i - 1].screen, samples[i + 1].screen), 1.0f);
            const float distance = std::max(
                DistancePointSegment2D(samples[i].screen, a.screen, b.screen),
                DistancePointSegment3D(samples[i].point.world, a.point.world, b.point.world) /
                    std::max(worldPerPixel, kMinSegmentLength));
            if (distance > bestDistance) {
                bestDistance = distance;
                bestIndex = i;
            }
        }
        if (bestIndex != range.first) {
            keep[bestIndex] = 1;
            stack.push_back({range.first, bestIndex});
            stack.push_back({bestIndex, range.last});
        }
    }

    std::vector<StrokeSample> result;
    result.reserve(samples.size());
    for (size_t i = 0; i < samples.size(); ++i) {
        if (keep[i] != 0)
            result.push_back(samples[i]);
    }
    return result;
}

bool RetopoStrokeBuilder::InsertStrokeIntersections(
    std::vector<StrokeSample>& samples,
    RetopoGuideModel& guides,
    const RetopoSurfaceProjector& projector,
    const CameraState& camera,
    int viewportWidth,
    int viewportHeight) const {
    if (samples.size() < 2u || guides.Segments().empty())
        return true;

    SelectionProjector selectionProjector(camera, viewportWidth, viewportHeight);
    const std::vector<ExistingStrokeSpan> existing =
        CollectExistingStrokeSpans(guides, selectionProjector);
    std::vector<PendingStrokeIntersection> pending =
        FindStrokeIntersections(samples,
                                existing,
                                projector,
                                camera,
                                selectionProjector);
    RemoveTerminalAnchorSnapCrossings(samples, pending, guides, selectionProjector,
        RetopoGuidePicker::AnchorRadiusPixels(settings_.snapPixels));
    TrimTerminalSnapExcursions(samples, pending, settings_.snapPixels);
    if (samples.size() < 2u) return true;

    for (size_t i = 0; i < samples.size(); ++i) {
        const auto& sample = samples[i];
        if (sample.snapSegment < 0 || sample.snapAnchor >= 0)
            continue;
        PendingStrokeIntersection attachment;
        attachment.segmentId = sample.snapSegment;
        attachment.segmentT = sample.snapSegmentT;
        attachment.point = sample.point;
        attachment.segmentWorld = sample.point.world;
        attachment.attachmentSample = static_cast<int>(i);
        pending.push_back(std::move(attachment));
    }
    if (pending.empty())
        return true;

    SplitExistingSegmentsAtIntersections(pending, guides);
    if (std::any_of(pending.begin(), pending.end(), [](const auto& intersection) { return intersection.anchorId < 0; }))
        return false;
    for (const auto& attachment : pending) {
        if (attachment.attachmentSample < 0 || attachment.anchorId < 0)
            continue;
        auto& sample = samples[static_cast<size_t>(attachment.attachmentSample)];
        sample.snapAnchor = attachment.anchorId;
        sample.snapSegment = -1;
        sample.point = attachment.point;
    }
    std::erase_if(pending, [](const auto& attachment) { return attachment.attachmentSample >= 0; });
    InsertIntersectionSamples(samples, std::move(pending));
    return true;
}

bool RetopoStrokeBuilder::BuildStrokeSegments(
    std::vector<StrokeSample>& samples,
    RetopoGuideModel& guides) const {
    if (samples.size() < 2u)
        return true;

    std::vector<int> breaks;
    breaks.reserve(samples.size());
    breaks.push_back(0);
    breaks.push_back(static_cast<int>(samples.size() - 1u));

    const float minCornerSpacing =
        std::max(settings_.sampleSpacing * 2.0f, 0.01f);
    auto spacedFromBreaks = [&](int index, const std::vector<int>& candidates) {
        const Vec3 point = samples[static_cast<size_t>(index)].point.world;
        for (int existing : candidates) {
            if (index == existing)
                return false;
            if (Distance(samples[static_cast<size_t>(existing)].point.world, point) <
                minCornerSpacing) {
                return false;
            }
        }
        return true;
    };

    for (size_t i = 1u; i + 1u < samples.size(); ++i) {
        if (StrokeSampleIsPinned(samples[i])) {
            breaks.push_back(static_cast<int>(i));
            continue;
        }

        const float turnDegrees = StrokeTurnDegrees(samples, i);
        if (turnDegrees >= settings_.cornerAngleDegrees) {
            if (spacedFromBreaks(static_cast<int>(i), breaks))
                breaks.push_back(static_cast<int>(i));
        }
    }

    std::sort(breaks.begin(), breaks.end());
    breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());

    const StrokeSample& firstSample = samples.front();
    const StrokeSample& lastSample = samples.back();
    const bool closesOnStrokeStart =
        lastSample.snapAnchor == kStrokeStartSnapAnchorId;
    const bool closesOnExistingAnchor =
        firstSample.snapAnchor >= 0 &&
        firstSample.snapAnchor == lastSample.snapAnchor;

    std::vector<int> finalBreaks = breaks;
    if (closesOnStrokeStart || closesOnExistingAnchor) {
        const float maxCurvature = settings_.maxSegmentCurvatureDegrees;
        for (size_t span = 0; span + 1u < breaks.size(); ++span) {
            const int spanStart = breaks[span];
            const int spanEnd = breaks[span + 1u];
            if (spanEnd <= spanStart + 2)
                continue;

            float accumulated = 0.0f;
            for (int i = spanStart + 1; i < spanEnd; ++i) {
                accumulated += StrokeTurnDegrees(samples, static_cast<size_t>(i));
                if (accumulated < maxCurvature)
                    continue;

                if (spacedFromBreaks(i, finalBreaks)) {
                    finalBreaks.push_back(i);
                    accumulated = 0.0f;
                }
            }
        }
    }

    breaks = std::move(finalBreaks);
    std::sort(breaks.begin(), breaks.end());
    breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());

    std::vector<int> anchorIds;
    anchorIds.reserve(breaks.size());
    for (int index : breaks) {
        const StrokeSample& sample = samples[static_cast<size_t>(index)];
        const bool isEndpoint =
            index == 0 || index == static_cast<int>(samples.size() - 1u);
        const bool isCorner = isEndpoint ||
                              (sample.snapAnchor < 0 &&
                               sample.snapSegment < 0 &&
                               !sample.intersection);
        anchorIds.push_back(
            guides.EnsureAnchorForSample(sample, isCorner, sample.intersection));
    }

    if (std::any_of(anchorIds.begin(), anchorIds.end(), [](int id) { return id < 0; }))
        return false;

    std::vector<int> created;
    for (size_t b = 0; b + 1u < breaks.size(); ++b) {
        const int anchorA = anchorIds[b];
        const int anchorB = anchorIds[b + 1u];
        if (anchorA < 0 || anchorB < 0)
            continue;

        const int first = breaks[b];
        const int last = breaks[b + 1u];
        const bool symmetryLineOnlySpan =
            samples[static_cast<size_t>(first)].symmetryLine &&
            samples[static_cast<size_t>(last)].symmetryLine &&
            std::all_of(samples.begin() + first,
                        samples.begin() + last + 1,
                        [](const StrokeSample& sample) {
                            return sample.symmetryLine;
                        });
        if (symmetryLineOnlySpan)
            continue;

        std::vector<SurfacePoint> controls;
        controls.reserve(static_cast<size_t>(last - first + 1));
        for (int i = first; i <= last; ++i)
            controls.push_back(samples[static_cast<size_t>(i)].point);

        const int id = guides.AddSegment(anchorA,
                                         anchorB,
                                         std::move(controls),
                                         false,
                                         {},
                                         0.0f,
                                         1.0f,
                                         true);
        if (id >= 0) created.push_back(id);
    }
    const bool closedStroke = !created.empty() && created.size() + 1u == anchorIds.size() && anchorIds.front() == anchorIds.back();
    const bool symmetryHalfLoop =
        !created.empty() && !samples.empty() &&
        samples.front().symmetryLine && samples.back().symmetryLine &&
        anchorIds.front() != anchorIds.back();
    if (closedStroke || symmetryHalfLoop)
        for (int id : created) guides.FindSegment(id)->loopId = created.front();
    return true;
}

} // namespace clay::retopo
