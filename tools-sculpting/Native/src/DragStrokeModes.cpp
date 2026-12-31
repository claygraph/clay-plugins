#include "DragStrokeModes.h"

#include "ExactSurfaceBrush.h"
#include "StrokeCommit.h"

#include <clay_abi/clay_profiler.h>

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace clay::sculpting {

namespace {

constexpr SurfaceSlideSolverSettings kDefaultSlideSettings;

void RecordSlideWalkCounters(const clay::ext::HostContext& hostCtx,
                             const SurfaceSlideWalkStats& stats) noexcept {
    const auto* profiler = hostCtx.QueryInterface<ClayProfilerApi>(CLAY_IFACE_PROFILER);
    if (!profiler || !profiler->register_counter || !profiler->add_counter)
        return;
    const ClayProfilerCounterHandle calls =
        profiler->register_counter("BrushSlideSurfaceWalkCalls", "mesh", nullptr);
    const ClayProfilerCounterHandle steps =
        profiler->register_counter("BrushSlideSurfaceWalkSteps", "mesh", nullptr);
    const ClayProfilerCounterHandle clamps =
        profiler->register_counter("BrushSlideSurfaceWalkClamps", "mesh", nullptr);
    profiler->add_counter(calls, stats.walkCalls);
    profiler->add_counter(steps, stats.walkSteps);
    profiler->add_counter(clamps, stats.clampedWalks);
}

int SolverCountClamped(float value, float fallback, int minValue, int maxValue) noexcept {
    const float source = std::isfinite(value) ? value : fallback;
    const int rounded = static_cast<int>(std::lround(source));
    return std::clamp(rounded, minValue, maxValue);
}

void FindDragStrokeVertices(const MeshSnapshot& snapshot,
                            const Mat4& worldTransform,
                            const Mat4& invWorldTransform,
                            const BrushHitResult& brushHit,
                            const DragStrokeSettings& settings,
                            BrushQueryScratch& scratch,
                            std::vector<VertexInBrush>& outVertices) {
    if (settings.falloffType == DragFalloffType::Surface && brushHit.faceIndex >= 0) {
        snapshot.FindVerticesInBrushGeodesic(
            worldTransform,
            brushHit.hitPoint,
            brushHit.faceIndex,
            brushHit.worldRadius,
            settings.hardness,
            true,
            scratch,
            outVertices);
    } else {
        snapshot.FindVerticesInBrushEuclidean(
            worldTransform,
            invWorldTransform,
            brushHit.hitPoint,
            brushHit.worldRadius,
            settings.hardness,
            true,
            scratch,
            outVertices);
    }
}

void FindGrabStrokeVertices(const MeshSnapshot& snapshot,
                            const Mat4& worldTransform,
                            const Mat4& invWorldTransform,
                            const BrushHitResult& brushHit,
                            const DragStrokeSettings& settings,
                            BrushQueryScratch& scratch,
                            std::vector<VertexInBrush>& outVertices) {
    if (settings.falloffType == DragFalloffType::Surface && brushHit.faceIndex >= 0) {
        if (FindVerticesInBrushExactGeodesic(
                snapshot,
                worldTransform,
                invWorldTransform,
                brushHit.hitPoint,
                brushHit.faceIndex,
                brushHit.worldRadius,
                settings.hardness,
                outVertices)) {
            return;
        }
    }

    FindDragStrokeVertices(
        snapshot, worldTransform, invWorldTransform, brushHit, settings, scratch, outVertices);
}

class GrabDragStrokeMode final : public IDragStrokeMode {
public:
    const char* StrokeName() const noexcept override { return "Drag"; }

    bool Begin(const clay::ext::HostContext& hostCtx,
               const clay::ext::ToolHost& toolHost,
               const ClayViewportCamera& camera,
               MeshSnapshot& snapshot,
               const Mat4& worldTransform,
               const Mat4& invWorldTransform,
               const BrushHitResult& brushHit,
               const DragStrokeSettings& settings) override {
        (void)hostCtx;
        (void)toolHost;
        Clear();
        if (!snapshot.IsValid())
            return false;

        snapshot_ = &snapshot;
        primPath_ = snapshot.PrimPath();
        invWorldFallback_ = invWorldTransform;

        std::vector<VertexInBrush>& vertsInBrush = scratch_.vertices;
        FindGrabStrokeVertices(
            snapshot, worldTransform, invWorldTransform, brushHit, settings, scratch_, vertsInBrush);

        vertices_.reserve(vertsInBrush.size());
        for (const VertexInBrush& vib : vertsInBrush) {
            Vec3 orig;
            if (!snapshot.TryReadCurrentPosition(vib.index, orig))
                continue;
            const uint32_t stableId = snapshot.StableVertexId(vib.index);
            if (stableId == CLAY_INVALID_INDEX)
                continue;
            vertices_.push_back({vib.index, stableId, orig, orig, vib.falloff});
        }

        if (vertices_.empty()) {
            Clear();
            return false;
        }

        Vec3 forward;
        ExtractCameraAxes(camera, worldRight_, worldUp_, forward);
        worldPerPixel_ = brushHit.worldPerPixel;
        return true;
    }

    void ApplyMove(const clay::ext::HostContext& hostCtx,
                   const clay::ext::ToolHost& toolHost,
                   float deltaX,
                   float deltaY,
                   float totalDeltaX,
                   float totalDeltaY) override {
        (void)totalDeltaX;
        (void)totalDeltaY;
        if (vertices_.empty() || !snapshot_)
            return;

        if (!EnsureMeshEditable(hostCtx, toolHost, primPath_)) {
            RestoreOriginal(hostCtx);
            Clear();
            return;
        }

        const float worldDeltaX = deltaX * worldPerPixel_;
        const float worldDeltaY = -deltaY * worldPerPixel_;
        const Vec3 worldDelta = worldRight_ * worldDeltaX + worldUp_ * worldDeltaY;

        Mat4 currentWorld;
        const Mat4 invWorld = TryGetMeshWorldTransform(hostCtx, primPath_, currentWorld)
                                  ? currentWorld.Inverse()
                                  : invWorldFallback_;
        const Vec3 localDelta = invWorld.TransformVector(worldDelta);

        dirtyStableIds_.clear();
        previewPositions_.clear();
        dirtyStableIds_.reserve(vertices_.size());
        previewPositions_.reserve(vertices_.size());

        auto& livePositions = snapshot_->MutableCurrentPositions();
        for (CachedVertex& v : vertices_) {
            v.currentPos += localDelta * v.falloff;
            if (v.denseIndex >= 0 && static_cast<size_t>(v.denseIndex) < livePositions.size())
                livePositions[static_cast<size_t>(v.denseIndex)] = v.currentPos;
            dirtyStableIds_.push_back(v.stableId);
            previewPositions_.push_back(v.currentPos);
        }

        if (!dirtyStableIds_.empty()) {
            (void)ApplyInteractivePositions(
                hostCtx, primPath_, "Drag Stroke Preview", dirtyStableIds_, previewPositions_);
        }
    }

    void CollectCommitData(std::vector<uint32_t>& outStableIds,
                           std::vector<Vec3>& outBeforePositions,
                           std::vector<Vec3>& outAfterPositions) const override {
        outStableIds.reserve(outStableIds.size() + vertices_.size());
        outBeforePositions.reserve(outBeforePositions.size() + vertices_.size());
        outAfterPositions.reserve(outAfterPositions.size() + vertices_.size());
        for (const CachedVertex& v : vertices_) {
            outStableIds.push_back(v.stableId);
            outBeforePositions.push_back(v.originalPos);
            outAfterPositions.push_back(v.currentPos);
        }
    }

    bool Empty() const noexcept override { return vertices_.empty(); }

    void Clear() override {
        snapshot_ = nullptr;
        primPath_.clear();
        vertices_.clear();
        scratch_ = BrushQueryScratch{};
        dirtyStableIds_.clear();
        previewPositions_.clear();
        worldRight_ = {1.0f, 0.0f, 0.0f};
        worldUp_ = {0.0f, 1.0f, 0.0f};
        worldPerPixel_ = 0.01f;
        invWorldFallback_ = Mat4::Identity();
    }

private:
    struct CachedVertex {
        int denseIndex = -1;
        uint32_t stableId = CLAY_INVALID_INDEX;
        Vec3 originalPos;
        Vec3 currentPos;
        float falloff = 0.0f;
    };

    void RestoreOriginal(const clay::ext::HostContext& hostCtx) {
        if (vertices_.empty() || primPath_.empty())
            return;
        std::vector<uint32_t> ids;
        std::vector<Vec3> pos;
        ids.reserve(vertices_.size());
        pos.reserve(vertices_.size());
        for (const CachedVertex& v : vertices_) {
            ids.push_back(v.stableId);
            pos.push_back(v.originalPos);
        }
        (void)RestorePositionsFinal(hostCtx, primPath_, "Restore Drag Stroke", ids, pos);
    }

    MeshSnapshot* snapshot_ = nullptr;
    std::string primPath_;
    std::vector<CachedVertex> vertices_;
    BrushQueryScratch scratch_;
    std::vector<uint32_t> dirtyStableIds_;
    std::vector<Vec3> previewPositions_;
    Vec3 worldRight_{1.0f, 0.0f, 0.0f};
    Vec3 worldUp_{0.0f, 1.0f, 0.0f};
    float worldPerPixel_ = 0.01f;
    Mat4 invWorldFallback_ = Mat4::Identity();
};

class SlideDragStrokeMode final : public IDragStrokeMode {
public:
    const char* StrokeName() const noexcept override { return "Drag (Slide)"; }

    bool Begin(const clay::ext::HostContext& hostCtx,
               const clay::ext::ToolHost& toolHost,
               const ClayViewportCamera& camera,
               MeshSnapshot& snapshot,
               const Mat4& worldTransform,
               const Mat4& invWorldTransform,
               const BrushHitResult& brushHit,
               const DragStrokeSettings& settings) override {
        (void)hostCtx;
        (void)toolHost;
        Clear();
        if (!snapshot.IsValid())
            return false;

        snapshot_ = &snapshot;
        primPath_ = snapshot.PrimPath();
        settings_ = settings.slideSolver;
        invWorldFallback_ = invWorldTransform;

        std::vector<VertexInBrush>& vertsInBrush = scratch_.vertices;
        FindDragStrokeVertices(
            snapshot, worldTransform, invWorldTransform, brushHit, settings, scratch_, vertsInBrush);

        const Vec3 seedLocalPoint = invWorldTransform.TransformPoint(brushHit.hitPoint);
        if (!BuildSolverPatch(brushHit.faceIndex, seedLocalPoint, vertsInBrush)) {
            Clear();
            return false;
        }

        Vec3 forward;
        ExtractCameraAxes(camera, worldRight_, worldUp_, forward);
        worldPerPixel_ = brushHit.worldPerPixel;
        return true;
    }

    void ApplyMove(const clay::ext::HostContext& hostCtx,
                   const clay::ext::ToolHost& toolHost,
                   float deltaX,
                   float deltaY,
                   float totalDeltaX,
                   float totalDeltaY) override {
        (void)deltaX;
        (void)deltaY;
        if (solver_.Empty() || !snapshot_)
            return;

        if (!EnsureMeshEditable(hostCtx, toolHost, primPath_)) {
            RestoreOriginal(hostCtx);
            Clear();
            return;
        }

        const float worldDeltaX = totalDeltaX * worldPerPixel_;
        const float worldDeltaY = -totalDeltaY * worldPerPixel_;
        const Vec3 worldDelta = worldRight_ * worldDeltaX + worldUp_ * worldDeltaY;

        Mat4 currentWorld;
        const Mat4 invWorld = TryGetMeshWorldTransform(hostCtx, primPath_, currentWorld)
                                  ? currentWorld.Inverse()
                                  : invWorldFallback_;
        const Vec3 localDelta = invWorld.TransformVector(worldDelta);

        SurfaceSlideWalkStats stats;
        solver_.Solve(localDelta, stats);
        RecordSlideWalkCounters(hostCtx, stats);
        accumulatedStats_.walkCalls += stats.walkCalls;
        accumulatedStats_.walkSteps += stats.walkSteps;
        accumulatedStats_.clampedWalks += stats.clampedWalks;
        accumulatedStats_.substeps += stats.substeps;
        accumulatedStats_.iterations += stats.iterations;

        outputScratch_.clear();
        dirtyStableIds_.clear();
        previewPositions_.clear();
        solver_.AppendOutputs(outputScratch_);
        dirtyStableIds_.reserve(outputScratch_.size());
        previewPositions_.reserve(outputScratch_.size());

        auto& livePositions = snapshot_->MutableCurrentPositions();
        for (const SurfaceSlideParticleOutput& out : outputScratch_) {
            const uint32_t stableId = snapshot_->StableVertexId(out.id);
            if (stableId == CLAY_INVALID_INDEX)
                continue;
            dirtyStableIds_.push_back(stableId);
            previewPositions_.push_back(out.localPosition);
            if (out.id >= 0 && static_cast<size_t>(out.id) < livePositions.size())
                livePositions[static_cast<size_t>(out.id)] = out.localPosition;
            const auto slotIt = outputSlotByDense_.find(out.id);
            if (slotIt != outputSlotByDense_.end())
                currentOutputPositions_[slotIt->second] = out.localPosition;
        }

        if (!dirtyStableIds_.empty()) {
            (void)ApplyInteractivePositions(
                hostCtx, primPath_, "Drag Slide Preview", dirtyStableIds_, previewPositions_);
        }
    }

    void CollectCommitData(std::vector<uint32_t>& outStableIds,
                           std::vector<Vec3>& outBeforePositions,
                           std::vector<Vec3>& outAfterPositions) const override {
        outStableIds.reserve(outStableIds.size() + outputStableIds_.size());
        outBeforePositions.reserve(outBeforePositions.size() + originalOutputPositions_.size());
        outAfterPositions.reserve(outAfterPositions.size() + currentOutputPositions_.size());
        outStableIds.insert(outStableIds.end(), outputStableIds_.begin(), outputStableIds_.end());
        outBeforePositions.insert(
            outBeforePositions.end(), originalOutputPositions_.begin(), originalOutputPositions_.end());
        outAfterPositions.insert(
            outAfterPositions.end(), currentOutputPositions_.begin(), currentOutputPositions_.end());
    }

    SurfaceSlideWalkStats WalkStats() const noexcept override { return accumulatedStats_; }
    bool Empty() const noexcept override { return outputStableIds_.empty(); }

    void Clear() override {
        solver_.Clear();
        snapshot_ = nullptr;
        primPath_.clear();
        settings_ = SurfaceSlideSolverSettings{};
        scratch_ = BrushQueryScratch{};
        particlesScratch_.clear();
        supportDenseVerticesScratch_.clear();
        outputScratch_.clear();
        dirtyStableIds_.clear();
        previewPositions_.clear();
        outputDenseVertices_.clear();
        outputStableIds_.clear();
        originalOutputPositions_.clear();
        currentOutputPositions_.clear();
        outputSlotByDense_.clear();
        accumulatedStats_ = {};
        worldRight_ = {1.0f, 0.0f, 0.0f};
        worldUp_ = {0.0f, 1.0f, 0.0f};
        worldPerPixel_ = 0.01f;
        invWorldFallback_ = Mat4::Identity();
    }

private:
    bool BuildSolverPatch(int seedFace,
                          const Vec3& seedLocalPoint,
                          std::span<const VertexInBrush> vertsInBrush) {
        if (!snapshot_ || vertsInBrush.empty())
            return false;

        const int supportRings = SolverCountClamped(
            settings_.supportRings, kDefaultSlideSettings.supportRings, 1, 1024);
        const size_t maxSolverVertices = static_cast<size_t>(SolverCountClamped(
            settings_.maxSolverVertices, kDefaultSlideSettings.maxSolverVertices, 1, 1000000));

        std::unordered_map<int, float> grabWeights;
        grabWeights.reserve(vertsInBrush.size());

        std::unordered_map<int, int> ringByVertex;
        ringByVertex.reserve(std::min<size_t>(maxSolverVertices, vertsInBrush.size() * 8u + 32u));
        std::vector<int> queue;
        queue.reserve(std::min<size_t>(maxSolverVertices, vertsInBrush.size() * 8u + 32u));

        const auto addVertex = [&](int denseVertex, int ring) -> bool {
            if (denseVertex < 0 || static_cast<size_t>(denseVertex) >= snapshot_->VertexCount())
                return false;
            const auto found = ringByVertex.find(denseVertex);
            if (found != ringByVertex.end()) {
                if (ring < found->second)
                    found->second = ring;
                return true;
            }
            if (ringByVertex.size() >= maxSolverVertices)
                return false;
            ringByVertex.emplace(denseVertex, ring);
            queue.push_back(denseVertex);
            return true;
        };

        for (const VertexInBrush& vib : vertsInBrush) {
            if (!addVertex(vib.index, 0))
                continue;
            auto it = grabWeights.find(vib.index);
            if (it == grabWeights.end())
                grabWeights.emplace(vib.index, vib.falloff);
            else
                it->second = std::max(it->second, vib.falloff);
        }

        if (grabWeights.empty())
            return false;

        size_t cursor = 0u;
        while (cursor < queue.size()) {
            const int denseVertex = queue[cursor++];
            const int ring = ringByVertex[denseVertex];
            if (ring >= supportRings)
                continue;
            for (int neighbor : snapshot_->VertexNeighbors(denseVertex))
                (void)addVertex(neighbor, ring + 1);
        }

        particlesScratch_.clear();
        supportDenseVerticesScratch_.clear();
        outputDenseVertices_.clear();
        outputStableIds_.clear();
        originalOutputPositions_.clear();
        currentOutputPositions_.clear();
        outputSlotByDense_.clear();

        particlesScratch_.reserve(ringByVertex.size());
        supportDenseVerticesScratch_.reserve(ringByVertex.size());
        outputDenseVertices_.reserve(ringByVertex.size());
        outputStableIds_.reserve(ringByVertex.size());
        originalOutputPositions_.reserve(ringByVertex.size());
        currentOutputPositions_.reserve(ringByVertex.size());
        outputSlotByDense_.reserve(ringByVertex.size());

        for (const auto& [denseVertex, ring] : ringByVertex) {
            Vec3 originalPos;
            if (!snapshot_->TryReadOriginalPosition(denseVertex, originalPos))
                continue;
            const uint32_t stableId = snapshot_->StableVertexId(denseVertex);
            if (stableId == CLAY_INVALID_INDEX)
                continue;

            const auto grabIt = grabWeights.find(denseVertex);
            const float weight = (grabIt != grabWeights.end())
                                     ? std::clamp(grabIt->second, 0.0f, 1.0f)
                                     : 0.0f;
            const bool output = ring < supportRings;
            particlesScratch_.push_back({
                denseVertex,
                originalPos,
                weight,
                output,
                false,
                -1,
                denseVertex,
                {}
            });
            supportDenseVerticesScratch_.push_back(denseVertex);
            if (output) {
                const size_t slot = outputDenseVertices_.size();
                outputDenseVertices_.push_back(denseVertex);
                outputStableIds_.push_back(stableId);
                originalOutputPositions_.push_back(originalPos);
                currentOutputPositions_.push_back(originalPos);
                outputSlotByDense_[denseVertex] = slot;
            }
        }

        SurfaceSlideBuildInput input;
        input.surface = snapshot_;
        input.seedDenseFace = seedFace;
        input.seedLocalPoint = seedLocalPoint;
        input.particles = particlesScratch_;
        input.supportDenseVertices = supportDenseVerticesScratch_;
        input.settings = settings_;
        input.addDenseMeshConstraints = true;
        return solver_.Build(input);
    }

    void RestoreOriginal(const clay::ext::HostContext& hostCtx) {
        if (outputStableIds_.empty() || primPath_.empty())
            return;
        (void)RestorePositionsFinal(
            hostCtx, primPath_, "Restore Drag Stroke", outputStableIds_, originalOutputPositions_);
    }

    SurfaceSlideSolver solver_;
    MeshSnapshot* snapshot_ = nullptr;
    std::string primPath_;
    SurfaceSlideSolverSettings settings_;
    BrushQueryScratch scratch_;
    std::vector<SurfaceSlideParticleInput> particlesScratch_;
    std::vector<int> supportDenseVerticesScratch_;
    std::vector<SurfaceSlideParticleOutput> outputScratch_;
    std::vector<uint32_t> dirtyStableIds_;
    std::vector<Vec3> previewPositions_;
    std::vector<int> outputDenseVertices_;
    std::vector<uint32_t> outputStableIds_;
    std::vector<Vec3> originalOutputPositions_;
    std::vector<Vec3> currentOutputPositions_;
    std::unordered_map<int, size_t> outputSlotByDense_;
    SurfaceSlideWalkStats accumulatedStats_;
    Vec3 worldRight_{1.0f, 0.0f, 0.0f};
    Vec3 worldUp_{0.0f, 1.0f, 0.0f};
    float worldPerPixel_ = 0.01f;
    Mat4 invWorldFallback_ = Mat4::Identity();
};

} // namespace

std::unique_ptr<IDragStrokeMode> CreateDragStrokeMode(DragBrushMode mode) {
    if (mode == DragBrushMode::Slide)
        return std::make_unique<SlideDragStrokeMode>();
    return std::make_unique<GrabDragStrokeMode>();
}

} // namespace clay::sculpting
