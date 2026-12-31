#include "CutLoopPreview.h"
#include "CutPathPlanner.h"
#include "M2Common.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

constexpr const char* kCutPathChannel = "mesh.cut.path";
constexpr const char* kCutPreviewChannel = "mesh.cut.preview";
constexpr const char* kCutPointChannel = "mesh.cut.points";
constexpr const char* kCutEdgeLoopChannel = "mesh.cut.edgeLoop";
constexpr const char* kCutSnapChannel = "mesh.cut.snaps";
constexpr const char* kCutScreenSliceChannel = "mesh.cut.screenSlice";

constexpr float kVertexSnapPixels = 10.0f;
constexpr float kScreenSliceStartPixels = 5.0f;
constexpr int32_t kMaxDivisions = 64;
constexpr int32_t kMaxSnapPoints = 10;

struct PlacedCutPoint {
    CutEdgePoint edgePoint;
    Vec3 worldPosition{};
};

struct CutManualPreview {
    bool active = false;
    bool valid = false;
    bool snapping = false;
    bool closingLoop = false;
    CutEdgePoint point;
    Vec3 worldPosition{};
    std::vector<Vec3> worldPositions;
};

struct CutEdgeLoopState {
    bool active = false;
    bool valid = true;
    bool partial = false;
    std::vector<EdgeLoopResult> previews;
    std::vector<std::vector<Vec3>> worldPositionsByLoop;
};

struct CutSnapPreview {
    bool active = false;
    Vec3 edgeStartWorld{};
    Vec3 edgeEndWorld{};
};

struct CutScreenSliceState {
    bool pending = false;
    bool active = false;
    uint64_t viewportId = 0u;
    std::string meshId;
    Vec2 startScreen{};
    Vec2 endScreen{};
    Vec2 startLocal{};
    Vec2 endLocal{};
};

struct CutToolState {
    bool active = false;
    CutSettings settings;

    std::string activeMeshPath;
    M2MeshSnapshot mesh;

    std::vector<PlacedCutPoint> cutPoints;
    bool isDragging = false;
    int32_t movingPointIndex = -1;
    int32_t hoveredPointIndex = -1;
    bool hasOriginalPoint = false;
    PlacedCutPoint originalPointBeforeMove{};

    CutManualPreview manualPreview;
    CutEdgeLoopState edgeLoop;
    CutSnapPreview snapPreview;
    CutScreenSliceState screenSlice;

    bool hasLastPointer = false;
    Vec2 lastScreen{};
    ClayViewportCamera lastCamera{};
    bool ctrlHeld = false;
    bool shiftHeld = false;

    RetainedLineBatch retainedLoopLines;

    ~CutToolState() {
        retainedLoopLines.Release();
    }

    static bool ResolveRay(const ClayViewportCamera& cam,
                           float screenX,
                           float screenY,
                           const clay::ext::ToolHost* host,
                           Ray& outRay) noexcept {
        if (host) {
            Ray r;
            if (host->ScreenToRay(cam, screenX, screenY, r)) {
                r.direction = r.direction.Normalized();
                if (r.direction.LengthSq() > 1e-8f) {
                    outRay = r;
                    return true;
                }
            }
        }
        return ScreenToRay(cam, screenX, screenY, outRay);
    }

    static bool ResolveProject(const ClayViewportCamera& cam,
                               Vec3 worldPos,
                               Vec2& outScreen,
                               const clay::ext::ToolHost* host = nullptr) noexcept {
        Vec2 mathScreen{};
        if (!ProjectWorldToScreen(cam, worldPos, mathScreen))
            return false;
        if (host) {
            Vec2 sp{};
            if (host->ProjectWorldToScreen(cam, worldPos, sp) &&
                std::isfinite(sp.x) && std::isfinite(sp.y)) {
                outScreen = sp;
                return true;
            }
        }
        outScreen = mathScreen;
        return true;
    }

    std::vector<CutEdgePoint> ExtractPlacedEdgePoints() const {
        std::vector<CutEdgePoint> out;
        out.reserve(cutPoints.size());
        for (const auto& cp : cutPoints)
            out.push_back(cp.edgePoint);
        return out;
    }

    void ClearPreview() {
        manualPreview.active = false;
        manualPreview.valid = false;
        manualPreview.snapping = false;
        manualPreview.closingLoop = false;
        manualPreview.worldPositions.clear();
    }

    void ClearEdgeLoopPreview() {
        edgeLoop.active = false;
        edgeLoop.valid = true;
        edgeLoop.partial = false;
        edgeLoop.previews.clear();
        edgeLoop.worldPositionsByLoop.clear();
    }

    void ClearAllPoints(const clay::ext::ToolHost* host = nullptr) {
        snapPreview = {};
        cutPoints.clear();
        hoveredPointIndex = -1;
        isDragging = false;
        movingPointIndex = -1;
        hasOriginalPoint = false;
        ClearPreview();
        if (host)
            host->SetStatus("Cleared all cut points");
    }

    void ResetAll() {
        cutPoints.clear();
        isDragging = false;
        movingPointIndex = -1;
        hoveredPointIndex = -1;
        hasOriginalPoint = false;
        ClearPreview();
        ClearEdgeLoopPreview();
        screenSlice = {};
        snapPreview = {};
        ctrlHeld = false;
        shiftHeld = false;
        activeMeshPath.clear();
        mesh = {};
    }

    bool RefreshMesh(const clay::ext::HostContext& host) {
        const std::string path = ResolveActiveMeshPrimPath(host);
        if (path.empty()) {
            activeMeshPath.clear();
            mesh = {};
            return false;
        }
        M2MeshSnapshot next;
        if (!LoadMeshSnapshot(host, path, next, true, true, false))
            return false;

        const bool topologyChanged =
            (path != activeMeshPath) ||
            (next.topologyRevision != mesh.topologyRevision);
        if (topologyChanged) {
            cutPoints.clear();
            isDragging = false;
            movingPointIndex = -1;
            hoveredPointIndex = -1;
            hasOriginalPoint = false;
            ClearPreview();
            ClearEdgeLoopPreview();
            screenSlice = {};
            snapPreview = {};
        }
        activeMeshPath = path;
        mesh = std::move(next);
        return mesh.Valid();
    }

    bool IsClosingLoopPoint(const CutEdgePoint& ep) const noexcept {
        return cutPoints.size() >= 3u && CutEdgePointsEqual(ep, cutPoints.front().edgePoint);
    }

    void UpdateSnapPreviewForEdge(uint32_t v1, uint32_t v2) {
        snapPreview = {};
        if (!settings.IsSnapMode() || !mesh.Valid() ||
            v1 >= mesh.VertexCount() || v2 >= mesh.VertexCount() || v1 == v2) {
            return;
        }
        snapPreview.edgeStartWorld = mesh.worldPositions[v1];
        snapPreview.edgeEndWorld = mesh.worldPositions[v2];
        snapPreview.active = true;
    }

    float SnapToPoints(float t,
                       uint32_t v1,
                       uint32_t v2,
                       const ClayViewportCamera& cam,
                       Vec2 cursor,
                       const clay::ext::ToolHost* host) const {
        if (!settings.IsSnapMode() || !mesh.Valid() ||
            v1 >= mesh.VertexCount() || v2 >= mesh.VertexCount()) {
            return t;
        }
        const int32_t magnetCount = std::clamp(settings.magnets, 1, kMaxSnapPoints);
        const float divisions = static_cast<float>(magnetCount + 1);
        const Vec3 p1 = mesh.worldPositions[v1];
        const Vec3 p2 = mesh.worldPositions[v2];

        float bestT = t;
        float bestDist = std::numeric_limits<float>::max();
        for (int32_t i = 1; i <= magnetCount; ++i) {
            const float magnetT = static_cast<float>(i) / divisions;
            const Vec3 worldPos = Lerp(p1, p2, magnetT);
            Vec2 sp{};
            if (!ResolveProject(cam, worldPos, sp, host))
                continue;
            const float dist = Distance(sp, cursor);
            if (dist <= bestDist) {
                bestDist = dist;
                bestT = magnetT;
            }
        }
        return bestT;
    }

    int32_t PickExistingPointIndex(const ClayViewportCamera& cam,
                                   Vec2 screenPos,
                                   const clay::ext::ToolHost* host) const {
        if (cutPoints.empty())
            return -1;
        int32_t closestIdx = -1;
        float closestDist = kVertexSnapPixels;
        for (size_t i = 0; i < cutPoints.size(); ++i) {
            Vec2 sp{};
            if (!ResolveProject(cam, cutPoints[i].worldPosition, sp, host))
                continue;
            const float dist = Distance(sp, screenPos);
            if (dist < closestDist) {
                closestDist = dist;
                closestIdx = static_cast<int32_t>(i);
            }
        }
        return closestIdx;
    }

    bool CheckExistingPointSnapping(const ClayViewportCamera& cam,
                                    Vec2 screenPos,
                                    const clay::ext::ToolHost* host,
                                    CutEdgePoint& outEp) const {
        const int32_t idx = PickExistingPointIndex(cam, screenPos, host);
        if (idx < 0)
            return false;
        outEp = cutPoints[static_cast<size_t>(idx)].edgePoint;
        return outEp.Valid();
    }

    bool PickEdgePointOnMesh(const ClayViewportCamera& cam,
                             Vec2 screenPos,
                             const Ray& ray,
                             const clay::ext::ToolHost* host,
                             CutEdgePoint& outEp) {
        snapPreview.active = false;
        outEp = {};
        if (!mesh.Valid())
            return false;

        const auto faceHit = mesh.Raycast(ray, false, true);
        if (!faceHit.hit || faceHit.denseFace >= mesh.FaceCount())
            return false;

        std::vector<uint32_t> facesToCheck;
        facesToCheck.push_back(faceHit.denseFace);
        const auto& hitRing = mesh.faces[faceHit.denseFace];
        for (size_t i = 0; i < hitRing.size(); ++i) {
            const uint32_t u = hitRing[i];
            const uint32_t v = hitRing[(i + 1u) % hitRing.size()];
            for (uint32_t adj : mesh.FacesOfEdgeDense(u, v)) {
                if (adj != faceHit.denseFace &&
                    mesh.IsFaceVisibleDense(adj) &&
                    std::find(facesToCheck.begin(), facesToCheck.end(), adj) == facesToCheck.end()) {
                    facesToCheck.push_back(adj);
                }
            }
        }

        const Vec3 localPoint = faceHit.localPoint;
        float closestDist = std::numeric_limits<float>::max();
        uint32_t bestV1 = kInvalidId;
        uint32_t bestV2 = kInvalidId;
        float bestT = 0.0f;
        std::vector<uint64_t> checkedEdges;

        for (uint32_t fi : facesToCheck) {
            const auto& face = mesh.faces[fi];
            for (size_t i = 0; i < face.size(); ++i) {
                const uint32_t v1 = face[i];
                const uint32_t v2 = face[(i + 1u) % face.size()];
                const uint64_t ek = PackEdgeKey(v1, v2);
                if (std::find(checkedEdges.begin(), checkedEdges.end(), ek) != checkedEdges.end())
                    continue;
                checkedEdges.push_back(ek);

                const Vec3 p1 = mesh.localPositions[v1];
                const Vec3 p2 = mesh.localPositions[v2];
                const float edgeLen = Distance(p1, p2);
                if (edgeLen < 0.0001f)
                    continue;
                const Vec3 edgeDir = (p2 - p1) * (1.0f / edgeLen);
                const float t = std::clamp((localPoint - p1).Dot(edgeDir) / edgeLen, 0.0f, 1.0f);
                const Vec3 closest = p1 + edgeDir * (t * edgeLen);
                const float dist = Distance(localPoint, closest);
                if (dist < closestDist) {
                    closestDist = dist;
                    bestV1 = v1;
                    bestV2 = v2;
                    bestT = t;
                }
            }
        }

        if (bestV1 == kInvalidId || bestV2 == kInvalidId)
            return false;

        UpdateSnapPreviewForEdge(bestV1, bestV2);

        CutEdgePoint existingSnap;
        if (CheckExistingPointSnapping(cam, screenPos, host, existingSnap)) {
            outEp = existingSnap;
            return true;
        }

        Vec2 sp1{}, sp2{};
        const bool ok1 = ResolveProject(cam, mesh.worldPositions[bestV1], sp1, host);
        const bool ok2 = ResolveProject(cam, mesh.worldPositions[bestV2], sp2, host);
        const float d1 = ok1 ? Distance(sp1, screenPos) : std::numeric_limits<float>::max();
        const float d2 = ok2 ? Distance(sp2, screenPos) : std::numeric_limits<float>::max();

        if (!settings.IsSnapMode() && d1 <= kVertexSnapPixels && d1 <= d2) {
            bestT = 0.0f;
        } else if (!settings.IsSnapMode() && d2 <= kVertexSnapPixels) {
            bestT = 1.0f;
        } else {
            bestT = SnapToPoints(bestT, bestV1, bestV2, cam, screenPos, host);
        }

        outEp = CutEdgePoint{bestV1, bestV2, std::clamp(bestT, 0.0f, 1.0f)};
        return outEp.Valid();
    }

    bool IsImpossibleCut(const CutEdgePoint& ep, int32_t movingIdx = -1) const noexcept {
        auto isRedundant = [&](const CutEdgePoint& a, const CutEdgePoint& b) -> bool {
            if (!cutPoints.empty() && CutEdgePointsEqual(a, cutPoints.front().edgePoint))
                return false;
            return CutPointsShareEdge(mesh, a, b);
        };
        if (movingIdx == -1) {
            if (cutPoints.empty())
                return false;
            const CutEdgePoint& last = cutPoints.back().edgePoint;
            return !CutPointsShareFace(mesh, ep, last) || isRedundant(ep, last);
        }
        if (movingIdx > 0) {
            const CutEdgePoint& prev = cutPoints[static_cast<size_t>(movingIdx - 1)].edgePoint;
            if (!CutPointsShareFace(mesh, ep, prev) || isRedundant(ep, prev))
                return true;
        }
        if (movingIdx + 1 < static_cast<int32_t>(cutPoints.size())) {
            const CutEdgePoint& next = cutPoints[static_cast<size_t>(movingIdx + 1)].edgePoint;
            if (!CutPointsShareFace(mesh, ep, next) || isRedundant(ep, next))
                return true;
        }
        return false;
    }

    void UpdatePreview(const CutEdgePoint& ep) {
        manualPreview.point = ep;
        manualPreview.worldPosition = CutEdgePointWorldPos(mesh, ep);
        manualPreview.active = true;
        manualPreview.worldPositions.clear();

        const auto placed = ExtractPlacedEdgePoints();
        manualPreview.valid = !IsCutPointLocked(mesh, ep) && !IsDuplicateCutPoint(mesh, placed, ep);
        if (manualPreview.valid && cutPoints.empty()) {
            manualPreview.worldPositions.push_back(manualPreview.worldPosition);
        } else if (manualPreview.valid && !cutPoints.empty()) {
            const bool closing = IsClosingLoopPoint(ep);
            std::vector<CutEdgePoint> previewPath;
            if (PlanCutPath(mesh, cutPoints.back().edgePoint, ep, settings, closing, previewPath) &&
                previewPath.size() >= 2u) {
                manualPreview.point = previewPath.back();
                manualPreview.worldPosition = CutEdgePointWorldPos(mesh, manualPreview.point);
                manualPreview.valid = !PathWouldDuplicateExistingPoint(placed, previewPath);
                manualPreview.worldPositions.reserve(previewPath.size());
                for (const auto& pt : previewPath)
                    manualPreview.worldPositions.push_back(CutEdgePointWorldPos(mesh, pt));
            } else {
                manualPreview.valid = false;
                manualPreview.worldPositions.push_back(cutPoints.back().worldPosition);
                manualPreview.worldPositions.push_back(manualPreview.worldPosition);
            }
        }
        if (!manualPreview.valid && manualPreview.worldPositions.empty() && !cutPoints.empty()) {
            manualPreview.worldPositions.push_back(cutPoints.back().worldPosition);
            manualPreview.worldPositions.push_back(manualPreview.worldPosition);
        }

        manualPreview.closingLoop = IsClosingLoopPoint(manualPreview.point);
        manualPreview.snapping = (ep.t <= 0.001f || ep.t >= 0.999f) || manualPreview.closingLoop;
    }

    void PlaceEdgePoint(const CutEdgePoint& ep, const clay::ext::ToolHost& host) {
        const auto placed = ExtractPlacedEdgePoints();
        if (cutPoints.empty()) {
            if (IsCutPointLocked(mesh, ep)) {
                host.SetStatus("Edge is locked.", CLAY_SEVERITY_WARNING);
                return;
            }
            if (IsDuplicateCutPoint(mesh, placed, ep)) {
                host.SetStatus("Duplicate point");
                return;
            }
            cutPoints.push_back(PlacedCutPoint{ep, CutEdgePointWorldPos(mesh, ep)});
            return;
        }

        const bool closing = IsClosingLoopPoint(ep);
        std::vector<CutEdgePoint> path;
        if (!PlanCutPath(mesh, cutPoints.back().edgePoint, ep, settings, closing, path) ||
            path.size() < 2u) {
            host.SetStatus("Could not route cut across faces");
            return;
        }
        if (PathWouldDuplicateExistingPoint(placed, path)) {
            host.SetStatus("Duplicate point");
            return;
        }

        const size_t startSize = cutPoints.size();
        cutPoints.reserve(cutPoints.size() + path.size() - 1u);
        for (size_t i = 1u; i < path.size(); ++i) {
            cutPoints.push_back(PlacedCutPoint{path[i], CutEdgePointWorldPos(mesh, path[i])});
        }
        if (cutPoints.size() > startSize + 1u) {
            host.SetStatus("Routed cut path");
        }
    }

    bool ExecuteCutPaths(const clay::ext::ToolHost& host,
                         const std::vector<std::vector<CutEdgePoint>>& paths,
                         const std::vector<bool>& loops,
                         std::string* outError = nullptr) {
        if (!mesh.Valid() || paths.empty() || paths.size() != loops.size())
            return false;

        Json jsonPaths = Json::Array();
        Json jsonLoops = Json::Array();

        for (size_t pi = 0; pi < paths.size(); ++pi) {
            if (paths[pi].size() < 2u)
                continue;
            Json pts = Json::Array();
            for (const CutEdgePoint& ep : paths[pi]) {
                if (!ep.Valid() || ep.v1 >= mesh.VertexCount() || ep.v2 >= mesh.VertexCount())
                    continue;
                pts.Push(Json::Object({
                    {"v1Id", static_cast<uint64_t>(mesh.StableVertexId(ep.v1))},
                    {"v2Id", static_cast<uint64_t>(mesh.StableVertexId(ep.v2))},
                    {"t", static_cast<double>(std::clamp(ep.t, 0.0f, 1.0f))},
                }));
            }
            if (pts.Size() >= 2u) {
                jsonPaths.Push(std::move(pts));
                jsonLoops.Push(static_cast<bool>(loops[pi]));
            }
        }
        if (jsonPaths.Size() == 0u)
            return false;

        const Json args = Json::Object({
            {"meshId", activeMeshPath},
            {"paths", std::move(jsonPaths)},
            {"loops", std::move(jsonLoops)},
        });
        std::string err;
        const bool ok = host.ExecuteCommandJson("mesh.cutPath", args.Dump().c_str(), nullptr, &err);
        if (outError)
            *outError = err;
        return ok;
    }

    void CommitCut(const clay::ext::ToolHost& host) {
        snapPreview = {};
        if (cutPoints.size() < 2u || !mesh.Valid())
            return;

        std::vector<CutEdgePoint> points = ExtractPlacedEdgePoints();
        bool isLoop = false;
        if (points.size() >= 3u && CutEdgePointsEqual(points.back(), points.front())) {
            isLoop = true;
            points.pop_back();
        }

        std::string err;
        const bool ok = ExecuteCutPaths(host, {points}, {isLoop}, &err);
        cutPoints.clear();
        hoveredPointIndex = -1;
        ClearPreview();

        if (!ok) {
            host.SetStatus(err.empty() ? "Cut failed" : err.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        RefreshMesh(GetM2Host());
        host.SetStatus(isLoop ? "Cut loop applied" : "Cut path applied");
    }

    void UpdateEdgeLoopPreview(const ClayViewportCamera& cam,
                               Vec2 screenPos,
                               const Ray& ray,
                               const clay::ext::ToolHost* host) {
        snapPreview.active = false;
        if (!mesh.Valid()) {
            ClearEdgeLoopPreview();
            return;
        }

        const auto faceHit = mesh.Raycast(ray, false, true);
        if (!faceHit.hit || faceHit.denseFace >= mesh.FaceCount()) {
            ClearEdgeLoopPreview();
            return;
        }

        const NearestEdgeHit nearest = FindNearestEdgeOnFace(mesh, faceHit.denseFace, faceHit.worldPoint);
        if (!nearest.hit) {
            ClearEdgeLoopPreview();
            return;
        }

        UpdateSnapPreviewForEdge(nearest.v1, nearest.v2);
        const float hoverT = SnapToPoints(nearest.t, nearest.v1, nearest.v2, cam, screenPos, host);
        const CutEdgePoint hoverPoint{nearest.v1, nearest.v2, hoverT};

        if (shiftHeld && settings.mode == CutMode::SingleCut) {
            edgeLoop.previews.clear();
            edgeLoop.worldPositionsByLoop.clear();
            edgeLoop.partial = true;

            std::vector<CutEdgePoint> partialPath;
            const auto placed = ExtractPlacedEdgePoints();
            if (!cutPoints.empty() &&
                ComputePartialEdgeLoop(mesh, cutPoints.back().edgePoint, hoverPoint.EdgeKey(),
                                       settings.GetLoopPlacementMode(), partialPath) &&
                !PathWouldDuplicateExistingPoint(placed, partialPath)) {
                EdgeLoopResult previewRes;
                previewRes.points = std::move(partialPath);
                previewRes.isLoop = false;
                previewRes.valid = true;

                std::vector<Vec3> worldPos;
                worldPos.reserve(previewRes.points.size());
                for (const auto& pt : previewRes.points)
                    worldPos.push_back(CutEdgePointWorldPos(mesh, pt));

                edgeLoop.previews.push_back(std::move(previewRes));
                edgeLoop.worldPositionsByLoop.push_back(std::move(worldPos));
                edgeLoop.active = true;
                edgeLoop.valid = true;
            } else {
                edgeLoop.previews.clear();
                edgeLoop.worldPositionsByLoop.clear();
                edgeLoop.active = false;
                edgeLoop.valid = false;
                if (!cutPoints.empty()) {
                    edgeLoop.worldPositionsByLoop.push_back({
                        cutPoints.back().worldPosition,
                        CutEdgePointWorldPos(mesh, hoverPoint),
                    });
                    edgeLoop.active = true;
                }
            }
            return;
        }

        const int32_t divisionCount = (settings.mode == CutMode::MultipleCut)
            ? std::clamp(settings.divisions, 2, kMaxDivisions)
            : 1;
        if (settings.mode == CutMode::MultipleCut)
            snapPreview.active = false;

        edgeLoop.previews.clear();
        edgeLoop.previews.reserve(static_cast<size_t>(divisionCount));
        edgeLoop.worldPositionsByLoop.clear();
        edgeLoop.worldPositionsByLoop.reserve(static_cast<size_t>(divisionCount));
        edgeLoop.partial = false;
        edgeLoop.valid = true;

        const EdgeLoopPlacementMode mode = (settings.mode == CutMode::MultipleCut)
            ? EdgeLoopPlacementMode::Proportional
            : settings.GetLoopPlacementMode();

        for (int32_t div = 1; div <= divisionCount; ++div) {
            const float loopT = (divisionCount == 1)
                ? hoverT
                : (static_cast<float>(div) / static_cast<float>(divisionCount + 1));
            EdgeLoopResult loopRes = ComputeEdgeLoop(mesh, nearest.v1, nearest.v2, loopT, mode, true);
            if (!loopRes.valid || loopRes.points.size() < 2u)
                continue;
            std::vector<Vec3> worldPos;
            worldPos.reserve(loopRes.points.size());
            for (const auto& pt : loopRes.points)
                worldPos.push_back(CutEdgePointWorldPos(mesh, pt));
            if (worldPos.size() < 2u)
                continue;
            edgeLoop.previews.push_back(std::move(loopRes));
            edgeLoop.worldPositionsByLoop.push_back(std::move(worldPos));
        }

        edgeLoop.active = !edgeLoop.previews.empty();
        if (!edgeLoop.active)
            ClearEdgeLoopPreview();
    }

    void InsertEdgeLoop(const clay::ext::ToolHost& host) {
        snapPreview = {};
        if (!edgeLoop.active || !edgeLoop.valid || edgeLoop.previews.empty() || !mesh.Valid())
            return;

        const bool wasPartial = edgeLoop.partial;
        const std::string actionName = wasPartial
            ? "Insert partial edge loop"
            : (edgeLoop.previews.size() > 1u
                   ? "Insert edge loops"
                   : (edgeLoop.previews.front().isLoop ? "Insert edge loop" : "Insert edge strip"));

        std::vector<std::vector<CutEdgePoint>> paths;
        std::vector<bool> loops;
        paths.reserve(edgeLoop.previews.size());
        loops.reserve(edgeLoop.previews.size());
        for (const auto& prev : edgeLoop.previews) {
            paths.push_back(prev.points);
            loops.push_back(prev.isLoop);
        }

        std::string err;
        const bool ok = ExecuteCutPaths(host, paths, loops, &err);
        ClearEdgeLoopPreview();

        if (!ok) {
            host.SetStatus(err.empty() ? (actionName + " failed").c_str() : err.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        RefreshMesh(GetM2Host());
        host.SetStatus(actionName.c_str());
        if (wasPartial) {
            cutPoints.clear();
            hoveredPointIndex = -1;
        }
    }

    void InsertScreenPlaneCut(const clay::ext::ToolHost& host,
                              const ClayViewportCamera& cam,
                              Vec2 startScreen,
                              Vec2 endScreen) {
        if (!mesh.Valid())
            return;
        const ScreenSliceResult slice = ComputeScreenSlice(mesh, cam, startScreen, endScreen);
        if (slice.paths.empty()) {
            host.SetStatus("Screen cut did not cross the mesh");
            return;
        }
        std::string err;
        if (!ExecuteCutPaths(host, slice.paths, slice.loops, &err)) {
            host.SetStatus(err.empty() ? "Plane cut failed" : err.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        RefreshMesh(GetM2Host());
        const std::string msg = "Plane cut applied across " + std::to_string(slice.paths.size()) +
                                (slice.paths.size() == 1u ? " path" : " paths");
        host.SetStatus(msg.c_str());
    }

    bool TryDissolveHoveredEdge(const clay::ext::ToolHost& host, const Ray& ray) {
        if (!mesh.Valid())
            return false;
        const auto hit = mesh.Raycast(ray, false, true);
        if (!hit.hit || hit.denseFace >= mesh.FaceCount())
            return false;
        const NearestEdgeHit edgeHit = FindNearestEdgeOnFace(mesh, hit.denseFace, hit.worldPoint);
        if (!edgeHit.hit)
            return false;
        if (mesh.IsEdgeLockedDense(edgeHit.v1, edgeHit.v2)) {
            host.SetStatus("Edge is locked.", CLAY_SEVERITY_WARNING);
            return true;
        }

        const Json args = Json::Object({
            {"meshId", activeMeshPath},
            {"edges", Json::Array({
                Json::Array({static_cast<uint64_t>(edgeHit.v1), static_cast<uint64_t>(edgeHit.v2)})
            })},
        });
        std::string err;
        const bool ok = host.ExecuteCommandJson("mesh.dissolveEdges", args.Dump().c_str(), nullptr, &err);
        if (ok) {
            cutPoints.clear();
            hoveredPointIndex = -1;
            ClearPreview();
            ClearEdgeLoopPreview();
            snapPreview = {};
            RefreshMesh(GetM2Host());
            host.SetStatus("Edge deleted");
        } else {
            host.SetStatus(err.empty() ? "Could not delete edge" : err.c_str(), CLAY_SEVERITY_WARNING);
        }
        return true;
    }
};

} // namespace

bool RegisterCutTool(const clay::ext::HostContext& host,
                     clay::ext::ToolsRegistry& registry,
                     std::string& outError) {
    clay::ext::ViewportToolSpec<CutToolState> spec;
    spec.toolId = "cut";
    spec.displayName = "Cut";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 120;
    spec.flags = CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Click mesh edges to place cut points and press Enter to cut. "
        "Hold Ctrl to preview and insert an edge loop, or Ctrl+Shift for a partial loop. "
        "Drag from empty viewport space to slice across the mesh. Alt+Click an edge to dissolve it.";

    spec.onActivate = [](CutToolState& s, const clay::ext::ToolHost& host) {
        s.active = true;
        s.ResetAll();
        s.settings.divisions = 2;
        GetModelingHost().hotState.lastToolId = "cut";
        s.RefreshMesh(GetM2Host());
        clay::ext::Selection sel(GetM2Host());
        if (sel && !s.activeMeshPath.empty()) {
            sel.SetMode(CLAY_SELECT_VERTEX, s.activeMeshPath.c_str());
        }
        host.SetWantsPointerCapture(false);
    };

    spec.onDeactivate = [](CutToolState& s, const clay::ext::ToolHost& host) {
        s.active = false;
        host.SetWantsPointerCapture(false);
        s.ResetAll();
        s.retainedLoopLines.Release();
    };

    spec.onSceneWillChange = [](CutToolState& s) {
        s.ResetAll();
        s.retainedLoopLines.Release();
    };

    spec.onHistoryChanged = [](CutToolState& s, const clay::ext::ToolHost&) {
        if (!s.active)
            return;
        s.cutPoints.clear();
        s.isDragging = false;
        s.movingPointIndex = -1;
        s.hoveredPointIndex = -1;
        s.hasOriginalPoint = false;
        s.ClearPreview();
        s.ClearEdgeLoopPreview();
        s.screenSlice = {};
        s.snapPreview = {};
        s.RefreshMesh(GetM2Host());
    };

    spec.onUpdate = [](CutToolState& s, const clay::ext::ToolHost&) {
        if (!s.active)
            return;
        const std::string currentPath = ResolveActiveMeshPrimPath(GetM2Host());
        if (currentPath != s.activeMeshPath)
            s.RefreshMesh(GetM2Host());
    };

    spec.onPointerDown = [](CutToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        s.snapPreview.active = false;
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;
        s.screenSlice = {};

        if (!s.RefreshMesh(GetM2Host()))
            return false;

        const Vec2 screenPos(ev.screen_pos);
        s.hasLastPointer = true;
        s.lastScreen = screenPos;
        s.lastCamera = ev.camera;
        s.ctrlHeld = HasCtrl(ev.modifiers);
        s.shiftHeld = HasShift(ev.modifiers);

        Ray ray;
        if (ev.has_ray != CLAY_FALSE) {
            ray.origin = Vec3(ev.ray.origin);
            ray.direction = Vec3(ev.ray.direction).Normalized();
        } else if (!CutToolState::ResolveRay(ev.camera, screenPos.x, screenPos.y, &host, ray)) {
            return false;
        }

        if (HasAlt(ev.modifiers)) {
            return s.TryDissolveHoveredEdge(host, ray);
        }

        if (s.ctrlHeld) {
            s.ClearPreview();
            s.UpdateEdgeLoopPreview(ev.camera, screenPos, ray, &host);
            if (s.edgeLoop.active && s.edgeLoop.valid && !s.edgeLoop.previews.empty()) {
                s.InsertEdgeLoop(host);
            }
            return true;
        }

        const int32_t existingIdx = s.PickExistingPointIndex(ev.camera, screenPos, &host);
        if (existingIdx != -1) {
            if (existingIdx == 0 && s.cutPoints.size() >= 3u &&
                !s.IsImpossibleCut(s.cutPoints.front().edgePoint)) {
                s.isDragging = true;
                s.movingPointIndex = -1;
                s.hoveredPointIndex = -1;
                s.UpdatePreview(s.cutPoints.front().edgePoint);
                host.SetWantsPointerCapture(true);
                return true;
            }
            s.isDragging = true;
            s.movingPointIndex = existingIdx;
            s.hoveredPointIndex = existingIdx;
            s.originalPointBeforeMove = s.cutPoints[static_cast<size_t>(existingIdx)];
            s.hasOriginalPoint = true;
            host.SetWantsPointerCapture(true);
            return true;
        }

        CutEdgePoint ep;
        if (s.PickEdgePointOnMesh(ev.camera, screenPos, ray, &host, ep)) {
            s.isDragging = true;
            s.movingPointIndex = -1;
            s.hoveredPointIndex = -1;
            s.UpdatePreview(ep);
            host.SetWantsPointerCapture(true);
            return true;
        }

        if (!s.shiftHeld && s.mesh.Valid()) {
            const auto faceHit = s.mesh.Raycast(ray, false, true);
            if (!faceHit.hit) {
                s.ClearPreview();
                s.ClearEdgeLoopPreview();
                s.screenSlice.pending = true;
                s.screenSlice.active = false;
                s.screenSlice.viewportId = ev.camera.viewport_id;
                s.screenSlice.meshId = s.activeMeshPath;
                s.screenSlice.startScreen = screenPos;
                s.screenSlice.endScreen = screenPos;
                s.screenSlice.startLocal = Vec2(ev.viewport_pos);
                s.screenSlice.endLocal = Vec2(ev.viewport_pos);
                host.SetWantsPointerCapture(true);
            }
        }
        return true;
    };

    spec.onPointerMove = [](CutToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        s.snapPreview.active = false;
        const bool wasCtrl = s.ctrlHeld;
        const bool wasShift = s.shiftHeld;
        s.ctrlHeld = HasCtrl(ev.modifiers);
        s.shiftHeld = HasShift(ev.modifiers);

        const Vec2 screenPos(ev.screen_pos);
        s.hasLastPointer = true;
        s.lastScreen = screenPos;
        s.lastCamera = ev.camera;

        if (HasAlt(ev.modifiers)) {
            s.screenSlice = {};
            s.ClearPreview();
            s.ClearEdgeLoopPreview();
            return false;
        }

        if (s.screenSlice.pending) {
            if (s.ctrlHeld || s.shiftHeld || ev.camera.viewport_id != s.screenSlice.viewportId) {
                s.screenSlice = {};
                host.SetWantsPointerCapture(false);
                return true;
            }
            s.screenSlice.endScreen = screenPos;
            s.screenSlice.endLocal = Vec2(ev.viewport_pos);
            const Vec2 delta = s.screenSlice.endLocal - s.screenSlice.startLocal;
            if (delta.LengthSq() >= kScreenSliceStartPixels * kScreenSliceStartPixels) {
                s.screenSlice.active = true;
            }
            return true;
        }

        if (!s.RefreshMesh(GetM2Host()))
            return false;

        Ray ray;
        if (ev.has_ray != CLAY_FALSE) {
            ray.origin = Vec3(ev.ray.origin);
            ray.direction = Vec3(ev.ray.direction).Normalized();
        } else if (!CutToolState::ResolveRay(ev.camera, screenPos.x, screenPos.y, &host, ray)) {
            return false;
        }

        if (s.ctrlHeld) {
            if (!wasCtrl || wasShift != s.shiftHeld)
                s.ClearEdgeLoopPreview();
            s.UpdateEdgeLoopPreview(ev.camera, screenPos, ray, &host);
            s.ClearPreview();
            s.hoveredPointIndex = -1;
            if (s.isDragging) {
                s.isDragging = false;
                host.SetWantsPointerCapture(false);
            }
            return true;
        } else if (wasCtrl) {
            s.ClearEdgeLoopPreview();
        }

        if (!s.isDragging) {
            s.hoveredPointIndex = s.PickExistingPointIndex(ev.camera, screenPos, &host);
            if (s.hoveredPointIndex >= 0) {
                s.ClearPreview();
                return true;
            }
            CutEdgePoint ep;
            if (s.PickEdgePointOnMesh(ev.camera, screenPos, ray, &host, ep))
                s.UpdatePreview(ep);
            else
                s.ClearPreview();
            return false;
        }

        if (s.movingPointIndex != -1 &&
            static_cast<size_t>(s.movingPointIndex) < s.cutPoints.size()) {
            s.hoveredPointIndex = -1;
            CutEdgePoint ep;
            if (s.PickEdgePointOnMesh(ev.camera, screenPos, ray, &host, ep)) {
                s.cutPoints[static_cast<size_t>(s.movingPointIndex)] =
                    PlacedCutPoint{ep, CutEdgePointWorldPos(s.mesh, ep)};
            }
            return true;
        }

        s.hoveredPointIndex = -1;
        CutEdgePoint ep;
        if (s.PickEdgePointOnMesh(ev.camera, screenPos, ray, &host, ep))
            s.UpdatePreview(ep);
        else
            s.ClearPreview();
        return true;
    };

    spec.onPointerUp = [](CutToolState& s, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost& host) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT)
            return false;
        host.SetWantsPointerCapture(false);

        if (HasAlt(ev.modifiers)) {
            s.screenSlice = {};
            s.isDragging = false;
            s.movingPointIndex = -1;
            s.hoveredPointIndex = -1;
            s.hasOriginalPoint = false;
            s.ClearPreview();
            return false;
        }

        if (s.screenSlice.pending) {
            CutScreenSliceState slice = s.screenSlice;
            s.screenSlice = {};
            if (HasCtrl(ev.modifiers) || HasShift(ev.modifiers) ||
                ev.camera.viewport_id != slice.viewportId) {
                return true;
            }
            if (!s.RefreshMesh(GetM2Host()) || s.activeMeshPath != slice.meshId)
                return true;
            slice.endScreen = Vec2(ev.screen_pos);
            slice.endLocal = Vec2(ev.viewport_pos);
            const Vec2 delta = slice.endLocal - slice.startLocal;
            if (delta.LengthSq() >= kScreenSliceStartPixels * kScreenSliceStartPixels) {
                s.InsertScreenPlaneCut(host, ev.camera, slice.startScreen, slice.endScreen);
            }
            return true;
        }

        if (!s.isDragging)
            return false;

        const bool wasMoving = (s.movingPointIndex != -1);
        const int32_t movedIndex = s.movingPointIndex;
        s.isDragging = false;
        s.movingPointIndex = -1;
        s.hoveredPointIndex = -1;

        if (wasMoving && s.hasOriginalPoint &&
            movedIndex >= 0 && static_cast<size_t>(movedIndex) < s.cutPoints.size()) {
            const PlacedCutPoint finalPt = s.cutPoints[static_cast<size_t>(movedIndex)];
            if (CutEdgePointsEqual(s.originalPointBeforeMove.edgePoint, finalPt.edgePoint)) {
                s.hasOriginalPoint = false;
                s.ClearPreview();
                return true;
            }
            const auto placed = s.ExtractPlacedEdgePoints();
            if (s.mesh.Valid() &&
                (IsDuplicateCutPoint(s.mesh, placed, finalPt.edgePoint, movedIndex) ||
                 s.IsImpossibleCut(finalPt.edgePoint, movedIndex))) {
                s.cutPoints[static_cast<size_t>(movedIndex)] = s.originalPointBeforeMove;
                host.SetStatus("Invalid location - point reverted");
            }
            s.hasOriginalPoint = false;
            s.ClearPreview();
            return true;
        }

        if (s.manualPreview.active && s.manualPreview.valid) {
            s.PlaceEdgePoint(s.manualPreview.point, host);
        }
        s.ClearPreview();
        return true;
    };

    spec.onKeyDown = [](CutToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera& cam,
                        const clay::ext::ToolHost& host) -> bool {
        if (IsCtrlKey(key)) {
            s.ctrlHeld = true;
            if (s.hasLastPointer && s.RefreshMesh(GetM2Host())) {
                Ray ray;
                if (CutToolState::ResolveRay(cam, s.lastScreen.x, s.lastScreen.y, &host, ray)) {
                    s.UpdateEdgeLoopPreview(cam, s.lastScreen, ray, &host);
                    s.ClearPreview();
                }
            }
            return false;
        }
        if (IsShiftKey(key)) {
            s.shiftHeld = true;
            if (s.ctrlHeld && s.hasLastPointer && s.RefreshMesh(GetM2Host())) {
                Ray ray;
                if (CutToolState::ResolveRay(cam, s.lastScreen.x, s.lastScreen.y, &host, ray)) {
                    s.UpdateEdgeLoopPreview(cam, s.lastScreen, ray, &host);
                }
            }
            return false;
        }
        if (key == CLAY_KEY_ESCAPE) {
            if (s.screenSlice.pending) {
                s.screenSlice = {};
                host.SetWantsPointerCapture(false);
                return true;
            }
            s.ClearAllPoints(&host);
            s.ClearEdgeLoopPreview();
            return true;
        }
        if (IsEnterKey(key)) {
            if (s.edgeLoop.active && s.edgeLoop.valid && !s.edgeLoop.previews.empty()) {
                s.InsertEdgeLoop(host);
                return true;
            }
            if (s.cutPoints.size() >= 2u) {
                s.CommitCut(host);
            } else {
                host.SetStatus("Need at least 2 points to cut");
            }
            return true;
        }
        if (key == CLAY_KEY_BACKSPACE || key == CLAY_KEY_DELETE) {
            if (!s.cutPoints.empty()) {
                s.cutPoints.pop_back();
                s.hoveredPointIndex = -1;
                s.ClearPreview();
                return true;
            }
            return false;
        }
        return false;
    };

    spec.onKeyUp = [](CutToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera& cam,
                      const clay::ext::ToolHost& host) -> bool {
        if (IsCtrlKey(key)) {
            s.ctrlHeld = false;
            s.ClearEdgeLoopPreview();
            if (s.hasLastPointer && s.mesh.Valid()) {
                Ray ray;
                if (CutToolState::ResolveRay(cam, s.lastScreen.x, s.lastScreen.y, &host, ray)) {
                    CutEdgePoint ep;
                    if (s.PickEdgePointOnMesh(cam, s.lastScreen, ray, &host, ep))
                        s.UpdatePreview(ep);
                }
            }
        } else if (IsShiftKey(key)) {
            s.shiftHeld = false;
            if (s.ctrlHeld && s.hasLastPointer && s.mesh.Valid()) {
                Ray ray;
                if (CutToolState::ResolveRay(cam, s.lastScreen.x, s.lastScreen.y, &host, ray)) {
                    s.UpdateEdgeLoopPreview(cam, s.lastScreen, ray, &host);
                }
            }
        }
        return false;
    };

    spec.onDrawOverlay = [](CutToolState& s, const ClayViewportCamera& cam,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        if (!s.mesh.Valid())
            return;

        if (s.screenSlice.active && cam.viewport_id == s.screenSlice.viewportId) {
            const float pulse = 0.5f + 0.5f * std::sin(static_cast<float>(MonotonicSeconds()) * 6.0f);
            const Color4 col = Rgba8(255u,
                                     static_cast<uint8_t>(110.0f + pulse * 75.0f),
                                     35u,
                                     static_cast<uint8_t>(170.0f + pulse * 85.0f));
            DrawScreenLine(drawer, kCutScreenSliceChannel, s.screenSlice.startLocal, s.screenSlice.endLocal,
                           col, 3.0f + pulse * 2.0f);
        }

        if (s.cutPoints.size() >= 2u) {
            const Color4 pathCol = Rgba8(216, 106, 50, 215);
            for (size_t i = 0; i + 1u < s.cutPoints.size(); ++i) {
                drawer.Line(kCutPathChannel,
                            s.cutPoints[i].worldPosition,
                            s.cutPoints[i + 1u].worldPosition,
                            pathCol, 5.0f);
            }
        }

        if (s.manualPreview.active) {
            const Color4 prevCol = s.manualPreview.valid
                ? Rgba8(145, 240, 192, 210)
                : Rgba8(255, 70, 70, 205);
            if (s.manualPreview.worldPositions.size() >= 2u) {
                for (size_t i = 0; i + 1u < s.manualPreview.worldPositions.size(); ++i) {
                    drawer.Line(kCutPreviewChannel,
                                s.manualPreview.worldPositions[i],
                                s.manualPreview.worldPositions[i + 1u],
                                prevCol, 4.0f);
                }
            } else if (!s.cutPoints.empty()) {
                drawer.Line(kCutPreviewChannel,
                            s.cutPoints.back().worldPosition,
                            s.manualPreview.worldPosition,
                            prevCol, 4.0f);
            }
        }

        if (s.edgeLoop.active && !s.edgeLoop.worldPositionsByLoop.empty()) {
            std::vector<std::pair<Vec3, Vec3>> segs;
            for (size_t i = 0; i < s.edgeLoop.worldPositionsByLoop.size(); ++i) {
                const bool isLoop = s.edgeLoop.valid &&
                                    i < s.edgeLoop.previews.size() &&
                                    s.edgeLoop.previews[i].isLoop;
                const auto& positions = s.edgeLoop.worldPositionsByLoop[i];
                for (size_t j = 1u; j < positions.size(); ++j)
                    segs.emplace_back(positions[j - 1u], positions[j]);
                if (isLoop && positions.size() > 1u)
                    segs.emplace_back(positions.back(), positions.front());
            }
            const Color4 loopCol = s.edgeLoop.valid
                ? Rgba8(145, 240, 192, 210)
                : Rgba8(255, 70, 70, 205);
            s.retainedLoopLines.Draw(
                drawer, cam, kCutEdgeLoopChannel, "cut.edgeLoopPreview",
                segs, loopCol, 4.0f);
        }

        if (s.snapPreview.active && s.settings.IsSnapMode() && !s.screenSlice.pending) {
            const int32_t count = std::clamp(s.settings.magnets, 1, kMaxSnapPoints);
            const Color4 col = Rgba8(240, 228, 208, 255);
            const float divs = static_cast<float>(count + 1);
            for (int32_t i = 1; i <= count; ++i) {
                const float t = static_cast<float>(i) / divs;
                const Vec3 wp = Lerp(s.snapPreview.edgeStartWorld, s.snapPreview.edgeEndWorld, t);
                drawer.Point(kCutSnapChannel, wp, col, 5.0f, CLAY_OVERLAY_POINT_CIRCLE);
            }
        }

        const bool drawPreview = s.manualPreview.active && !s.ctrlHeld;
        if (!s.cutPoints.empty() || drawPreview) {
            if (!HasValidCamera(cam))
                return;
            ScreenPreviewBatch2D batch;
            const float margin = 11.0f;
            auto appendPoint = [&](Vec3 worldPos, PreviewPointState st) {
                Vec2 sp{};
                if (!ProjectWorldToScreen(cam, worldPos, sp))
                    return;
                const Vec2 localSp{sp.x - cam.viewport_x, sp.y - cam.viewport_y};
                if (localSp.x < -margin || localSp.x > cam.viewport_width + margin ||
                    localSp.y < -margin || localSp.y > cam.viewport_height + margin) {
                    return;
                }
                batch.AppendPreviewPoint(sp, st);
            };

            for (size_t i = 0; i < s.cutPoints.size(); ++i) {
                const auto& cp = s.cutPoints[i];
                uint32_t touchVert = kInvalidId;
                PreviewPointState st = PreviewPointState::Free;
                if (CutPointTouchesVertex(cp.edgePoint, touchVert, 0.001f) ||
                    (i > 0u && CutEdgePointsEqual(cp.edgePoint, s.cutPoints.front().edgePoint))) {
                    st = PreviewPointState::Welded;
                }
                if (s.isDragging && s.movingPointIndex == static_cast<int32_t>(i))
                    st = PreviewPointState::Active;
                else if (!s.isDragging && s.hoveredPointIndex == static_cast<int32_t>(i))
                    st = PreviewPointState::Hovered;
                appendPoint(cp.worldPosition, st);
            }

            if (drawPreview) {
                if (!s.manualPreview.valid) {
                    appendPoint(s.manualPreview.worldPosition, PreviewPointState::Invalid);
                } else if (s.isDragging) {
                    if (s.manualPreview.snapping)
                        appendPoint(s.manualPreview.worldPosition, PreviewPointState::WeldTarget);
                    appendPoint(s.manualPreview.worldPosition, PreviewPointState::Active);
                } else if (s.manualPreview.snapping) {
                    appendPoint(s.manualPreview.worldPosition, PreviewPointState::WeldTarget);
                } else {
                    appendPoint(s.manualPreview.worldPosition, PreviewPointState::Free);
                }
            }
            batch.Submit(drawer, kCutPointChannel, 2.0f);
        }
    };

    spec.collectOptions = [](const CutToolState& s, std::vector<clay::ext::ToolOptionValue>& options) {
        options.push_back(MakeEnumOption(
            "cutMode", "",
            s.settings.mode == CutMode::SingleCut ? "Single Cut" : "Multiple Cut",
            {"Single Cut", "Multiple Cut"}, true, true,
            "Single Cut places one cut; Multiple Cut inserts evenly spaced cuts. "
            "Hold Ctrl to preview; Ctrl + LMB inserts the preview."));

        if (s.settings.mode == CutMode::MultipleCut) {
            options.push_back(MakeIntOption(
                "divisions", "Divisions",
                std::clamp(s.settings.divisions, 2, kMaxDivisions), 2, kMaxDivisions, 2, false,
                "Number of cuts, evenly spaced along each crossed edge. "
                "Hold Ctrl to preview every cut; Ctrl + LMB inserts all cuts."));
        } else {
            const std::string placeStr =
                s.settings.placement == CutPlacementMode::Proportional ? "Proportional" :
                (s.settings.placement == CutPlacementMode::Distance ? "Distance" : "Snap");
            options.push_back(MakeEnumOption(
                "placement", "", placeStr, {"Proportional", "Distance", "Snap"}, true, true,
                "Proportional preserves edge percentage. Distance preserves world-space width. "
                "Snap picks an anchor for each manual point and carries the starting anchor through edge loops. "
                "Hold Ctrl to preview or Ctrl + LMB to insert a loop. "
                "Ctrl + Shift + LMB inserts a partial loop from the last ghost point."));

            if (s.settings.IsSnapMode()) {
                options.push_back(MakeIntOption(
                    "magnets", "Snap Points",
                    std::clamp(s.settings.magnets, 1, kMaxSnapPoints), 1, kMaxSnapPoints, 1, true,
                    "Number of snap points on the hovered edge. LMB places a ghost point "
                    "at the nearest anchor. Hold Ctrl to preview or Ctrl + LMB to insert a loop."));
            }
        }

        if (!s.cutPoints.empty()) {
            options.push_back(MakeLabelOption(
                "applyCutSection", "Apply Cut", "",
                "Apply or clear the pending ghost-point cut (Enter / Escape)."));
            options.push_back(MakeButtonOption(
                "commit", "Cut", s.cutPoints.size() >= 2u, "Apply Cut",
                "Apply the pending ghost-point cut without leaving the tool. Shortcut: Enter."));
            options.push_back(MakeButtonOption(
                "clear", "Clear", true, "Clear Points",
                "Remove all pending ghost points. Shortcut: Escape."));
        }

        options.push_back(MakeButtonOption(
            "apply", "Apply", true, "",
            "Finish this tool session and return to Select. Enter applies the pending cut without leaving the tool."));
        options.push_back(MakeButtonOption(
            "cancel", "Cancel", true, "",
            "Undo the tool session and return to Select. Escape clears pending ghost points without leaving the tool."));
    };

    spec.onOptionChanged = [](CutToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& host) {
        if (id == "commit" || id == "apply") {
            if (s.RefreshMesh(GetM2Host()))
                s.CommitCut(host);
        } else if (id == "clear") {
            s.ClearAllPoints(&host);
        } else if (id == "divisions") {
            s.settings.divisions = std::clamp(val.int_value, 2, kMaxDivisions);
            s.ClearEdgeLoopPreview();
        } else if (id == "magnets") {
            s.settings.magnets = std::clamp(val.int_value, 1, kMaxSnapPoints);
            s.ClearPreview();
            s.ClearEdgeLoopPreview();
            s.snapPreview = {};
        } else if (id == "cutMode" && val.string_value) {
            const std::string_view v(val.string_value);
            if (v == "Single Cut")
                s.settings.mode = CutMode::SingleCut;
            else if (v == "Multiple Cut")
                s.settings.mode = CutMode::MultipleCut;
            else
                return;
            s.ClearPreview();
            s.ClearEdgeLoopPreview();
            s.snapPreview = {};
        } else if (id == "placement" && val.string_value) {
            const std::string_view v(val.string_value);
            if (v == "Proportional")
                s.settings.placement = CutPlacementMode::Proportional;
            else if (v == "Distance")
                s.settings.placement = CutPlacementMode::Distance;
            else if (v == "Snap")
                s.settings.placement = CutPlacementMode::Snap;
            else
                return;
            s.ClearPreview();
            s.ClearEdgeLoopPreview();
            s.snapPreview = {};
        }
    };

    spec.collectHotkeyHints = [](const CutToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({"cut.place", "", "", "Place Cut Point", "Mouse", "Place a manual cut point along an edge.", "LMB", 0, true, ""});
        hints.push_back({"cut.loop", "", "", "Insert Edge Loop", "Tool", "Preview and insert an edge loop.", "Ctrl + LMB", 1, true, ""});
        hints.push_back({"cut.partial", "", "", "Partial Edge Loop", "Tool", "Insert a partial edge loop from the last cut point.", "Ctrl + Shift + LMB", 2, true, ""});
        hints.push_back({"cut.delete", "", "", "Delete Edge", "Tool", "Dissolve the hovered edge.", "Alt + LMB", 3, true, ""});
        hints.push_back({"cut.commit", "", "", "Apply Cut", "Tool", "Commit pending cut points.", "Enter", 4, true, ""});
        hints.push_back({"cut.clear", "", "", "Clear Cut Points", "Tool", "Clear pending cut points.", "Escape", 5, true, ""});
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
