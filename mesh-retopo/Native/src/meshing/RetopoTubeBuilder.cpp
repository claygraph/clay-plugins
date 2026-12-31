#include "meshing/RetopoTubeBuilder.h"
#include "tool/RetopoGeometry.h"
#include "meshing/RetopoTopology.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <limits>
#include <set>

namespace clay::retopo {
namespace {
struct Ring {
    int                  loopId = 0;
    std::set<int>        segments;
    std::set<int>        anchors;
    std::map<int, int>   from;
    Segment              curve;
    std::map<float, int> cuts;
};
void BindCurveEndpoints(Segment& curve, std::span<const Anchor> anchors) {
    const auto* a = FindAnchor(anchors, curve.anchorA);
    const auto* b = FindAnchor(anchors, curve.anchorB);
    if (!a || !b || curve.controls.size() < 2u || curve.renderPoints.size() < 2u)
        return;
    curve.controls.front()     = a->point;
    curve.controls.back()      = b->point;
    curve.renderPoints.front() = a->point.world;
    curve.renderPoints.back()  = b->point.world;
}

void PreserveAuthoredGeometry(Snapshot& result, const Snapshot& source) {
    std::map<int, const Anchor*>  anchors;
    std::map<int, const Segment*> segments;
    for (const auto& anchor : source.anchors)
        anchors.emplace(anchor.id, &anchor);
    for (const auto& segment : source.segments)
        segments.emplace(segment.id, &segment);
    for (auto& anchor : result.anchors)
        if (const auto at = anchors.find(anchor.id); at != anchors.end())
            anchor.point = at->second->point;
    for (auto& segment : result.segments) {
        const auto at = segments.find(segment.id);
        if (at != segments.end() && segment.anchorA == at->second->anchorA && segment.anchorB == at->second->anchorB) {
            segment.controls     = at->second->controls;
            segment.renderPoints = at->second->renderPoints;
        }
        BindCurveEndpoints(segment, result.anchors);
    }
}

using Graph = std::map<int, std::vector<const Segment*>>;

Graph GuideGraph(const Snapshot& source) {
    Graph graph;
    for (const auto& s : source.segments)
        if (s.patchGraph && !s.boundary) {
            graph[s.anchorA].push_back(&s);
            graph[s.anchorB].push_back(&s);
        }
    for (auto& [id, edges] : graph)
        std::sort(edges.begin(), edges.end(), [](auto* a, auto* b) { return a->id < b->id; });
    return graph;
}

std::set<int> FindBridges(const Graph& graph) {
    std::map<int, int> visit, low;
    std::set<int>      bridges;
    int                clock = 0;
    struct Frame {
        int    anchor, parent, edge;
        size_t next = 0;
    };
    std::vector<Frame> stack;
    stack.reserve(graph.size());
    for (const auto& [start, edges] : graph) {
        if (visit[start])
            continue;
        visit[start] = low[start] = ++clock;
        stack.push_back({start, -1, -1});
        while (!stack.empty()) {
            auto&       frame    = stack.back();
            const auto& adjacent = graph.at(frame.anchor);
            if (frame.next == adjacent.size()) {
                const auto completed = frame;
                stack.pop_back();
                if (completed.parent >= 0) {
                    low[completed.parent] = std::min(low[completed.parent], low[completed.anchor]);
                    if (low[completed.anchor] > visit[completed.parent])
                        bridges.insert(completed.edge);
                }
                continue;
            }
            const auto* edge = adjacent[frame.next++];
            if (edge->id == frame.edge)
                continue;
            const int to = edge->anchorA == frame.anchor ? edge->anchorB : edge->anchorA;
            if (visit[to])
                low[frame.anchor] = std::min(low[frame.anchor], visit[to]);
            else {
                visit[to] = low[to] = ++clock;
                stack.push_back({to, frame.anchor, edge->id});
            }
        }
    }
    return bridges;
}

std::vector<Ring> FindRings(const Graph& graph, const std::set<int>& bridges) {
    std::vector<Ring> rings;
    std::set<int>     visited;
    for (const auto& [start, edges] : graph) {
        if (visited.contains(start))
            continue;
        Ring             ring;
        std::vector<int> queue{start};
        bool             simple = true;
        visited.insert(start);
        for (size_t i = 0; i < queue.size(); ++i) {
            const int at     = queue[i];
            int       degree = 0;
            ring.anchors.insert(at);
            for (auto* edge : graph.at(at))
                if (!bridges.contains(edge->id)) {
                    ++degree;
                    ring.segments.insert(edge->id);
                    const int to = edge->anchorA == at ? edge->anchorB : edge->anchorA;
                    if (visited.insert(to).second)
                        queue.push_back(to);
                }
            simple = simple && degree == 2;
        }
        if (simple && !ring.segments.empty())
            rings.push_back(std::move(ring));
    }
    return rings;
}

Segment RingCurve(const Graph& graph, Ring& ring, int start) {
    Segment curve;
    int     at = start, previous = -1;
    for (size_t step = 0; step < ring.segments.size(); ++step) {
        const Segment* edge = nullptr;
        for (auto* candidate : graph.at(at))
            if (ring.segments.contains(candidate->id) && candidate->id != previous) {
                edge = candidate;
                break;
            }
        if (!edge)
            return {};
        const bool forward  = edge->anchorA == at;
        ring.from[edge->id] = at;
        std::vector<SurfacePoint> points;
        const float               length   = PolylineLength(edge->renderPoints);
        float                     distance = 0;
        for (size_t i = 0; i < edge->renderPoints.size(); ++i) {
            if (i)
                distance += Distance(edge->renderPoints[i - 1u], edge->renderPoints[i]);
            auto point = SampleSurfaceControlFrame(edge->controls, length > 0 ? distance / length : 0);
            if (edge->controls.size() == edge->renderPoints.size() &&
                DistanceSq(edge->controls[i].world, edge->renderPoints[i]) == 0)
                point = edge->controls[i];
            point.world = edge->renderPoints[i];
            points.push_back(std::move(point));
        }
        if (!forward)
            std::reverse(points.begin(), points.end());
        for (size_t i = 0; i < points.size(); ++i) {
            if (!curve.controls.empty() && i == 0)
                continue;
            curve.controls.push_back(points[i]);
            curve.renderPoints.push_back(points[i].world);
        }
        previous = edge->id;
        at       = forward ? edge->anchorB : edge->anchorA;
    }
    if (at != start)
        return {};
    return curve;
}

Segment RingArc(const Segment& curve, float first, float last) {
    Segment arc;
    auto    append = [&](SurfacePoint point) {
        arc.renderPoints.push_back(point.world);
        arc.controls.push_back(std::move(point));
    };
    auto sample = [&](float t) { return SampleSegmentSurfacePoint(curve, t - std::floor(t)); };
    append(sample(first));
    const float length = PolylineLength(curve.renderPoints);
    if (length > 0)
        for (int turn = 0; turn < 2; ++turn) {
            float distance = 0;
            for (size_t i = 0; i + 1u < curve.renderPoints.size(); ++i) {
                if (i)
                    distance += Distance(curve.renderPoints[i - 1u], curve.renderPoints[i]);
                const float t = distance / length + float(turn);
                if (t <= first || t >= last)
                    continue;
                auto point  = curve.controls[i];
                point.world = curve.renderPoints[i];
                append(std::move(point));
            }
        }
    append(sample(last));
    return arc;
}

float SegmentDistanceSquared(Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
    const Vec3  u = b - a, v = d - c, w = a - c;
    const float uu = u.Dot(u), vv = v.Dot(v), uv = u.Dot(v);
    if (uu <= 1e-12f || vv <= 1e-12f)
        return DistanceSq(a, c);
    const float uw = u.Dot(w), vw = v.Dot(w);
    const float determinant = uu * vv - uv * uv;
    float       s = determinant > uu * vv * 1e-7f ? std::clamp((uv * vw - vv * uw) / determinant, 0.0f, 1.0f) : 0.0f;
    float       t = (uv * s + vw) / vv;
    if (t < 0.0f) {
        t = 0.0f;
        s = std::clamp(-uw / uu, 0.0f, 1.0f);
    }
    if (t > 1.0f) {
        t = 1.0f;
        s = std::clamp((uv - uw) / uu, 0.0f, 1.0f);
    }
    return DistanceSq((a + u * s), c + v * t);
}

} // namespace

namespace {
float Wrap(float t) {
    return t - std::floor(t);
}
float RingParameter(const Ring& ring, Vec3 point) {
    float       best = std::numeric_limits<float>::max(), parameter = 0.0f, distance = 0.0f;
    const float length = PolylineLength(ring.curve.renderPoints);
    for (size_t i = 1; i < ring.curve.renderPoints.size(); ++i) {
        const Vec3  a = ring.curve.renderPoints[i - 1u], b = ring.curve.renderPoints[i], edge = b - a;
        const float t = edge.LengthSq() > 0.0f ? std::clamp((point - a).Dot(edge) / edge.LengthSq(), 0.0f, 1.0f) : 0.0f;
        const float d = DistanceSq(point, a + edge * t);
        if (d < best) {
            best      = d;
            parameter = (distance + edge.Length() * t) / length;
        }
        distance += edge.Length();
    }
    return Wrap(parameter);
}
float InsertCut(Ring& ring, float t, int anchor = -1) {
    t = Wrap(t);
    for (auto& [existing, id] : ring.cuts)
        if (std::min(Wrap(t - existing), Wrap(existing - t)) < 1e-5f) {
            if (id < 0 && anchor >= 0)
                id = anchor;
            return existing;
        }
    ring.cuts[t] = anchor;
    return t;
}

std::vector<Ring> AuthoredRings(const Snapshot& source, const Graph& graph, bool buildCurves = true) {
    std::map<int, Ring> groups;
    for (const auto& s : source.segments)
        if (s.patchGraph && !s.boundary) {
            const int id = s.loopId > 0 ? s.loopId : (s.closed ? s.id : 0);
            if (!id)
                continue;
            groups[id].segments.insert(s.id);
            groups[id].anchors.insert(s.anchorA);
            groups[id].anchors.insert(s.anchorB);
        }
    auto              detectedRings = FindRings(graph, FindBridges(graph));
    std::vector<Ring> rings;
    for (auto& [id, ring] : groups) {
        bool valid = true;
        for (int anchor : ring.anchors) {
            int degree = 0;
            for (auto* s : graph.at(anchor))
                if (ring.segments.contains(s->id))
                    ++degree;
            valid = valid && degree == 2;
        }
        if (valid) {
            ring.loopId = id;
            rings.push_back(std::move(ring));
        }
    }
    for (auto& ring : detectedRings)
        if (std::none_of(rings.begin(), rings.end(), [&](const auto& known) {
                for (int id : ring.segments)
                    if (known.segments.contains(id))
                        return true;
                return false;
            })) {
            ring.loopId = *ring.segments.begin();
            rings.push_back(std::move(ring));
        }
    std::sort(rings.begin(), rings.end(),
              [](const auto& a, const auto& b) { return *a.segments.begin() < *b.segments.begin(); });
    if (!buildCurves)
        return rings;
    for (auto& ring : rings) {
        ring.curve = RingCurve(graph, ring, *ring.anchors.begin());
        for (int anchor : ring.anchors)
            InsertCut(ring, RingParameter(ring, FindAnchor(source.anchors, anchor)->point.world), anchor);
    }
    std::erase_if(rings, [](const auto& ring) {
        return ring.curve.controls.size() < 3u || ring.from.size() != ring.segments.size();
    });
    return rings;
}
struct Rail {
    float            a = 0.0f, b = 0.0f;
    Segment          curve;
    std::vector<int> segments;
};
struct Band {
    size_t               a = 0, b = 0;
    std::vector<Rail>    rails;
    float                direction      = 1.0f;
    float                zeroRailOffset = 0.0f;
    bool                 autoDiscovered = false;
    std::vector<float>   sites;
    std::vector<Segment> connections;
};
float MapAcross(const Band& band, float t) {
    if (band.rails.empty())
        return Wrap(band.zeroRailOffset + band.direction * t);
    const float phase    = Wrap(t - band.rails.front().a);
    size_t      interval = band.rails.size() - 1u;
    for (size_t i = 1; i < band.rails.size(); ++i)
        if (phase < Wrap(band.rails[i].a - band.rails.front().a)) {
            interval = i - 1u;
            break;
        }
    const auto& left  = band.rails[interval];
    const bool  last  = interval + 1u == band.rails.size();
    const auto& right = last ? band.rails.front() : band.rails[interval + 1u];
    const float x = Wrap(left.a - band.rails.front().a), y = last ? 1.0f : Wrap(right.a - band.rails.front().a);
    const float u = Wrap(band.direction * (left.b - band.rails.front().b));
    const float v = last ? 1.0f : Wrap(band.direction * (right.b - band.rails.front().b));
    return Wrap(band.rails.front().b + band.direction * (u + (v - u) * (phase - x) / (y - x)));
}
bool ChooseCorrespondence(Band& band, const std::vector<Ring>& rings) {
    if (band.rails.empty()) {
        float best          = std::numeric_limits<float>::max();
        float bestDirection = 1.0f;
        float bestOffset    = 0.0f;
        for (float direction : {1.0f, -1.0f}) {
            for (int shift = 0; shift < 32; ++shift) {
                const float offset = static_cast<float>(shift) / 32.0f;
                float       cost   = 0.0f;
                for (int i = 0; i < 16; ++i) {
                    const float tA = static_cast<float>(i) / 16.0f;
                    const float tB = Wrap(offset + direction * tA);
                    cost += DistanceSq(
                        SampleSegmentSurfacePoint(rings[band.a].curve, tA).world,
                        SampleSegmentSurfacePoint(rings[band.b].curve, tB).world);
                }
                if (cost < best) {
                    best          = cost;
                    bestDirection = direction;
                    bestOffset    = offset;
                }
            }
        }
        band.direction      = bestDirection;
        band.zeroRailOffset = bestOffset;
        return best < std::numeric_limits<float>::max();
    }
    std::sort(band.rails.begin(), band.rails.end(), [](const auto& a, const auto& b) { return a.a < b.a; });
    float best   = std::numeric_limits<float>::max();
    float chosen = 1.0f;
    for (float direction : {1.0f, -1.0f}) {
        band.direction = direction;
        bool  valid    = true;
        float previous = 0.0f;
        for (size_t i = 1; i < band.rails.size(); ++i) {
            const float phase = Wrap(direction * (band.rails[i].b - band.rails.front().b));
            if (band.rails[i].a - band.rails[i - 1u].a < 1e-5f || phase <= previous + 1e-5f)
                valid = false;
            previous = phase;
        }
        if (!valid)
            continue;
        float cost = 0.0f;
        for (int i = 0; i < 16; ++i) {
            const float t = Wrap(band.rails.front().a + i / 16.0f);
            cost += DistanceSq(
                SampleSegmentSurfacePoint(rings[band.a].curve, t).world,
                SampleSegmentSurfacePoint(rings[band.b].curve, MapAcross(band, t)).world);
        }
        if (cost < best) {
            best   = cost;
            chosen = direction;
        }
    }
    band.direction = chosen;
    return best < std::numeric_limits<float>::max();
}
RetopoTubeBand BandIdentity(const Band& band, const std::vector<Ring>& rings) {
    const int a = rings[band.a].loopId, b = rings[band.b].loopId;
    return {std::min(a, b), std::max(a, b)};
}

std::map<std::pair<size_t, size_t>, Band> CollectBands(const Snapshot& source, const Graph& graph,
                                                       const std::vector<Ring>& rings, bool buildCurves = true) {
    std::map<int, size_t> ringAt, ringSegment;
    for (size_t i = 0; i < rings.size(); ++i) {
        for (int anchor : rings[i].anchors)
            ringAt[anchor] = i;
        for (int segment : rings[i].segments)
            ringSegment[segment] = i;
    }
    std::map<std::pair<size_t, size_t>, Band> byPair;
    std::set<int>                             visitedRails;
    for (const auto& [start, index] : ringAt)
        for (auto* first : graph.at(start)) {
            if (ringSegment.contains(first->id) || visitedRails.contains(first->id))
                continue;
            Rail           rail;
            int            at   = start;
            const Segment* edge = first;
            while (edge && rail.segments.size() <= source.segments.size()) {
                const bool reverse = edge->anchorA != at;
                rail.segments.push_back(edge->id);
                for (size_t j = 0; buildCurves && j < edge->renderPoints.size(); ++j) {
                    if (!rail.curve.controls.empty() && j == 0u)
                        continue;
                    const float t = static_cast<float>(j) / (edge->renderPoints.size() - 1u);
                    const auto  p = SampleSegmentRenderPoint(*edge, reverse ? 1.0f - t : t);
                    rail.curve.controls.push_back(p);
                    rail.curve.renderPoints.push_back(p.world);
                }
                at = reverse ? edge->anchorA : edge->anchorB;
                if (ringAt.contains(at))
                    break;
                const auto& adjacent = graph.at(at);
                if (adjacent.size() != 2u)
                    break;
                edge = adjacent[0]->id == edge->id ? adjacent[1] : adjacent[0];
                if (ringSegment.contains(edge->id))
                    break;
            }
            if (!ringAt.contains(at) || ringAt.at(at) == index)
                continue;
            visitedRails.insert(rail.segments.begin(), rail.segments.end());
            const size_t other = ringAt.at(at), a = std::min(index, other), b = std::max(index, other);
            if (index != a) {
                std::reverse(rail.curve.controls.begin(), rail.curve.controls.end());
                std::reverse(rail.curve.renderPoints.begin(), rail.curve.renderPoints.end());
            }
            if (buildCurves) {
                rail.a = RingParameter(rings[a], rail.curve.controls.front().world);
                rail.b = RingParameter(rings[b], rail.curve.controls.back().world);
            }
            auto& band = byPair[{a, b}];
            band.a     = a;
            band.b     = b;
            band.rails.push_back(std::move(rail));
        }
    return byPair;
}
} // namespace

std::vector<RetopoTubeBand> FindRetopoTubeBands(const Snapshot& source) {
    const auto                  graph = GuideGraph(source);
    const auto                  rings = AuthoredRings(source, graph, false);
    const auto                  bands = CollectBands(source, graph, rings, false);
    std::vector<RetopoTubeBand> result;
    for (const auto& [pair, band] : bands)
        result.push_back(BandIdentity(band, rings));
    return result;
}

Snapshot BuildRetopoGuideNetworkSnapshot(const Snapshot& source, const RetopoSurfacePathBuilder& buildPaths,
                                         std::string& error, const RetopoSurfaceNetworkEmbedder& embed,
                                         RetopoTubeGuideMode mode, std::span<const RetopoTubeBand> bands,
                                         const RetopoAnnulusBandFinder&  findAnnulusBands,
                                         const RetopoBranchBridgeFinder& findBranchBridges) {
    error.clear();
    Snapshot result = source;
    if (embed) {
        if (!embed(result, error))
            return source;
    } else
        SplitRetopoNetworkIntersections(result, error);
    if (!error.empty())
        return source;
    const Snapshot        normalized = result;
    const auto            graph      = GuideGraph(normalized);
    const bool            needCurves = mode != RetopoTubeGuideMode::AuthoredOnly;
    auto                  rings      = AuthoredRings(normalized, graph, needCurves);
    std::map<int, size_t> ringSegment;
    for (size_t i = 0; i < rings.size(); ++i)
        for (int id : rings[i].segments)
            ringSegment[id] = i;
    auto byPair = CollectBands(normalized, graph, rings, needCurves);

    if (needCurves && findAnnulusBands && rings.size() >= 2u) {
        std::vector<std::pair<int, int>> surfaceLoopPairs;
        std::string                      annulusError;
        if (findAnnulusBands(normalized, surfaceLoopPairs, annulusError)) {
            std::map<int, size_t> ringByLoopId;
            for (size_t i = 0; i < rings.size(); ++i)
                ringByLoopId[rings[i].loopId] = i;
            for (const auto& [loopA, loopB] : surfaceLoopPairs) {
                const auto itA = ringByLoopId.find(loopA);
                const auto itB = ringByLoopId.find(loopB);
                if (itA == ringByLoopId.end() || itB == ringByLoopId.end() || itA->second == itB->second)
                    continue;
                const size_t a = std::min(itA->second, itB->second);
                const size_t b = std::max(itA->second, itB->second);
                if (!byPair.contains({a, b})) {
                    Band autoBand;
                    autoBand.a              = a;
                    autoBand.b              = b;
                    autoBand.autoDiscovered = true;
                    byPair.emplace(std::pair{a, b}, std::move(autoBand));
                }
            }
        }
    }

    struct PendingBranchBridge {
        size_t  ringA = 0;
        size_t  ringB = 0;
        float   tA    = 0.0f;
        float   tB    = 0.0f;
        Segment segment;
    };
    std::vector<PendingBranchBridge> branchBridges;
    if (needCurves && findBranchBridges && rings.size() >= 3u) {
        std::vector<RetopoBranchBridge> discovered;
        std::string                     branchError;
        if (findBranchBridges(normalized, discovered, branchError) && !discovered.empty()) {
            std::map<int, size_t> ringByLoopId;
            for (size_t i = 0; i < rings.size(); ++i)
                ringByLoopId[rings[i].loopId] = i;
            for (RetopoBranchBridge& bridge : discovered) {
                if (bridge.path.size() < 2u)
                    continue;
                const auto itA = ringByLoopId.find(bridge.loopA);
                const auto itB = ringByLoopId.find(bridge.loopB);
                if (itA == ringByLoopId.end() || itB == ringByLoopId.end() || itA->second == itB->second)
                    continue;
                const size_t rA = itA->second;
                const size_t rB = itB->second;
                if (byPair.contains({std::min(rA, rB), std::max(rA, rB)}))
                    continue;
                PendingBranchBridge pending;
                pending.ringA            = rA;
                pending.ringB            = rB;
                pending.tA               = RingParameter(rings[rA], bridge.path.front().world);
                pending.tB               = RingParameter(rings[rB], bridge.path.back().world);
                pending.segment.controls = std::move(bridge.path);
                pending.segment.renderPoints.reserve(pending.segment.controls.size());
                for (const SurfacePoint& sp : pending.segment.controls)
                    pending.segment.renderPoints.push_back(sp.world);
                branchBridges.push_back(std::move(pending));
            }
        }
    }

    if (mode == RetopoTubeGuideMode::Generate && !bands.empty())
        std::erase_if(byPair, [&](const auto& entry) {
            return std::find(bands.begin(), bands.end(), BandIdentity(entry.second, rings)) == bands.end();
        });
    if (byPair.empty() && branchBridges.empty()) {
        if (mode == RetopoTubeGuideMode::Generate)
            PreserveAuthoredGeometry(result, source);
        return result;
    }
    std::vector<std::pair<SurfacePoint, SurfacePoint>> endpoints;
    std::vector<std::pair<Band*, size_t>>              requests;
    std::set<size_t>                                   participating;
    for (const auto& [pair, band] : byPair) {
        participating.insert(band.a);
        participating.insert(band.b);
    }
    for (const PendingBranchBridge& br : branchBridges) {
        participating.insert(br.ringA);
        participating.insert(br.ringB);
    }
    const std::set<int> cappedLoops(source.cappedLoopIds.begin(), source.cappedLoopIds.end());
    auto                removeRingInteriors = [&]() {
        std::erase_if(result.faces, [&](const auto& face) {
            std::optional<size_t> owner;
            for (int id : face.segments) {
                std::optional<size_t> ring;
                if (ringSegment.contains(id))
                    ring = ringSegment.at(id);
                else {
                    const auto* s = FindSegment(std::span<const Segment>(result.segments), id);
                    for (size_t index : participating)
                        if (s && s->loopId == rings[index].loopId)
                            ring = index;
                }
                if (!ring || !participating.contains(*ring) || (owner && *owner != *ring))
                    return false;
                owner = ring;
            }
            if (!owner.has_value())
                return false;
            return !cappedLoops.contains(rings[*owner].loopId);
        });
    };
    if (mode == RetopoTubeGuideMode::AuthoredOnly) {
        removeRingInteriors();
        return result;
    }
    std::vector<std::pair<size_t, size_t>> dropAutoBands;
    for (auto& [pair, band] : byPair) {
        if (!ChooseCorrespondence(band, rings)) {
            if (band.autoDiscovered && mode == RetopoTubeGuideMode::AutoLoft) {
                dropAutoBands.push_back(pair);
                continue;
            }
            error = "Retopo tube rails have conflicting circular order. Draw junction patches for a branching region.";
            return source;
        }
        const auto& reference = rings[band.a].curve.controls.front().objectId;
        auto        same      = [&](const SurfacePoint& p) { return !reference.empty() && p.objectId == reference; };
        if (!std::all_of(rings[band.a].curve.controls.begin(), rings[band.a].curve.controls.end(), same) ||
            !std::all_of(rings[band.b].curve.controls.begin(), rings[band.b].curve.controls.end(), same) ||
            std::any_of(band.rails.begin(), band.rails.end(), [&](const auto& r) {
                return !std::all_of(r.curve.controls.begin(), r.curve.controls.end(), same);
            })) {
            if (band.autoDiscovered && mode == RetopoTubeGuideMode::AutoLoft) {
                dropAutoBands.push_back(pair);
                continue;
            }
            error = "Connect tube rings and their connector on one reference mesh.";
            return source;
        }
    }
    for (const auto& key : dropAutoBands)
        byPair.erase(key);

    std::map<size_t, float>                    ringPhase;
    std::map<std::pair<size_t, size_t>, float> bandBasePhase;
    for (const auto& [pair, band] : byPair) {
        if (!band.rails.empty()) {
            const float phaseA  = band.rails.front().a;
            bandBasePhase[pair] = phaseA;
            ringPhase.try_emplace(band.a, phaseA);
            ringPhase.try_emplace(band.b, MapAcross(band, phaseA));
        }
    }
    bool progressed = true;
    while (bandBasePhase.size() < byPair.size()) {
        progressed = false;
        for (const auto& [pair, band] : byPair) {
            if (bandBasePhase.contains(pair))
                continue;
            if (const auto itA = ringPhase.find(band.a); itA != ringPhase.end()) {
                const float phaseA  = itA->second;
                bandBasePhase[pair] = phaseA;
                ringPhase.try_emplace(band.b, MapAcross(band, phaseA));
                progressed = true;
            } else if (const auto itB = ringPhase.find(band.b); itB != ringPhase.end()) {
                const float phaseA  = Wrap(band.direction * (itB->second - band.zeroRailOffset));
                bandBasePhase[pair] = phaseA;
                ringPhase.try_emplace(band.a, phaseA);
                progressed = true;
            }
        }
        if (!progressed) {
            for (const auto& [pair, band] : byPair) {
                if (bandBasePhase.contains(pair))
                    continue;
                const float phaseA  = 0.0f;
                bandBasePhase[pair] = phaseA;
                ringPhase.try_emplace(band.a, phaseA);
                ringPhase.try_emplace(band.b, MapAcross(band, phaseA));
                break;
            }
        }
    }

    for (auto& [pair, band] : byPair) {
        for (const auto& rail : band.rails)
            band.sites.push_back(rail.a);
        if (band.rails.size() < 3u) {
            const float basePhase = bandBasePhase.contains(pair) ? bandBasePhase.at(pair) : 0.0f;
            for (int i = 0; i < 4; ++i)
                band.sites.push_back(Wrap(basePhase + i * 0.25f));
        }
        std::sort(band.sites.begin(), band.sites.end());
        band.sites.erase(
            std::unique(band.sites.begin(), band.sites.end(), [](float a, float b) { return b - a < 1e-5f; }),
            band.sites.end());
        band.connections.resize(band.sites.size());
        for (size_t i = 0; i < band.sites.size(); ++i) {
            const float a = band.sites[i], b = MapAcross(band, a);
            InsertCut(rings[band.a], a);
            InsertCut(rings[band.b], b);
            const auto rail = std::find_if(band.rails.begin(), band.rails.end(),
                                           [&](const auto& r) { return std::abs(a - r.a) < 1e-5f; });
            if (rail != band.rails.end())
                band.connections[i] = rail->curve;
            else {
                endpoints.push_back({SampleSegmentSurfacePoint(rings[band.a].curve, a),
                                     SampleSegmentSurfacePoint(rings[band.b].curve, b)});
                requests.push_back({&band, i});
            }
        }
    }
    participating.clear();
    for (const auto& [pair, band] : byPair) {
        participating.insert(band.a);
        participating.insert(band.b);
    }
    for (const PendingBranchBridge& br : branchBridges) {
        participating.insert(br.ringA);
        participating.insert(br.ringB);
        InsertCut(rings[br.ringA], br.tA);
        InsertCut(rings[br.ringB], br.tB);
    }
    if (endpoints.empty() && branchBridges.empty()) {
        removeRingInteriors();
        if (mode == RetopoTubeGuideMode::Generate)
            PreserveAuthoredGeometry(result, source);
        return result;
    }
    std::vector<std::vector<SurfacePoint>> paths;
    if (!endpoints.empty() &&
        (!buildPaths || !buildPaths(endpoints, paths, error) || paths.size() != endpoints.size())) {
        if (mode == RetopoTubeGuideMode::AutoLoft) {
            error.clear();
            removeRingInteriors();
            return result;
        }
        if (error.empty())
            error = "Retopo could not connect the tube rings on their reference surface.";
        return source;
    }
    for (size_t i = 0; i < requests.size(); ++i) {
        if (paths[i].size() < 2u) {
            if (mode == RetopoTubeGuideMode::AutoLoft) {
                error.clear();
                removeRingInteriors();
                return result;
            }
            error = "Retopo tube path did not reach both rings.";
            return source;
        }
        auto& connection    = requests[i].first->connections[requests[i].second];
        connection.controls = std::move(paths[i]);
        for (const auto& p : connection.controls)
            connection.renderPoints.push_back(p.world);
    }
    std::vector<std::pair<size_t, size_t>> invalidAutoBands;
    for (const auto& [pair, band] : byPair) {
        const float scale       = PolylineLength(rings[band.a].curve.renderPoints);
        const float tolerance   = std::max(scale * 1e-5f, 1e-6f);
        bool        bandInvalid = false;
        std::string bandReason;
        float       minPathLen = std::numeric_limits<float>::max();
        float       maxPathLen = 0.0f;
        for (size_t i = 0; i < band.connections.size() && !bandInvalid; ++i) {
            const auto& path    = band.connections[i].controls;
            float       pathLen = 0.0f;
            for (size_t x = 1; x < path.size(); ++x)
                pathLen += Distance(path[x - 1u].world, path[x].world);
            minPathLen = std::min(minPathLen, pathLen);
            maxPathLen = std::max(maxPathLen, pathLen);
            for (const auto& p : path)
                if (!IsFinite(p.world)) {
                    bandReason  = "Retopo tube path contains invalid positions.";
                    bandInvalid = true;
                    break;
                }
            if (bandInvalid)
                break;
            for (size_t other = 0; !embed && other < i && !bandInvalid; ++other)
                for (size_t x = 1; x < path.size() && !bandInvalid; ++x)
                    for (size_t y = 1; y < band.connections[other].controls.size(); ++y)
                        if (SegmentDistanceSquared(path[x - 1u].world, path[x].world,
                                                   band.connections[other].controls[y - 1u].world,
                                                   band.connections[other].controls[y].world) < tolerance * tolerance) {
                            bandReason  = "Retopo tube connections cross. Adjust the rail or add an intermediate loop.";
                            bandInvalid = true;
                            break;
                        }
            for (size_t ringIndex : {band.a, band.b}) {
                if (bandInvalid)
                    break;
                const auto& boundary  = rings[ringIndex].curve.renderPoints;
                float       travelled = 0.0f, total = pathLen;
                for (size_t x = 1; x < path.size() && !bandInvalid; ++x) {
                    const float before = travelled;
                    travelled += Distance(path[x - 1u].world, path[x].world);
                    if ((ringIndex == band.a && before < tolerance * 2.0f) ||
                        (ringIndex == band.b && total - travelled < tolerance * 2.0f))
                        continue;
                    for (size_t y = 1; y < boundary.size(); ++y)
                        if (SegmentDistanceSquared(path[x - 1u].world, path[x].world, boundary[y - 1u], boundary[y]) <
                            tolerance * tolerance) {
                            bandReason  = "Retopo tube connection leaves its ring boundaries. Add an intermediate loop.";
                            bandInvalid = true;
                            break;
                        }
                }
            }
        }
        if (!bandInvalid && band.autoDiscovered && minPathLen > 1e-6f && maxPathLen > minPathLen * 4.5f) {
            bandReason  = "Auto-detected loops have strongly asymmetric wrap distances.";
            bandInvalid = true;
        }
        if (bandInvalid) {
            if (mode == RetopoTubeGuideMode::AutoLoft) {
                invalidAutoBands.push_back(pair);
                continue;
            }
            error = bandReason;
            return source;
        }
    }
    if (!invalidAutoBands.empty()) {
        for (const auto& key : invalidAutoBands)
            byPair.erase(key);
        if (byPair.empty() && branchBridges.empty()) {
            removeRingInteriors();
            return result;
        }
        for (auto& ring : rings) {
            ring.cuts.clear();
            for (int anchor : ring.anchors)
                InsertCut(ring, RingParameter(ring, FindAnchor(normalized.anchors, anchor)->point.world), anchor);
        }
        participating.clear();
        for (const auto& [pair, band] : byPair) {
            participating.insert(band.a);
            participating.insert(band.b);
            for (float a : band.sites) {
                InsertCut(rings[band.a], a);
                InsertCut(rings[band.b], MapAcross(band, a));
            }
        }
        for (const PendingBranchBridge& br : branchBridges) {
            participating.insert(br.ringA);
            participating.insert(br.ringB);
            InsertCut(rings[br.ringA], br.tA);
            InsertCut(rings[br.ringB], br.tB);
        }
    }
    std::map<int, std::vector<std::pair<int, int>>> replacement;
    std::set<int>                                   replaced;
    for (size_t ringIndex : participating) {
        auto& ring = rings[ringIndex];
        for (auto& [t, anchor] : ring.cuts)
            if (anchor < 0) {
                Anchor point;
                point.id = anchor = result.nextAnchorId++;
                point.point       = SampleSegmentSurfacePoint(ring.curve, t);
                result.anchors.push_back(point);
            }
        std::vector<Segment> arcs;
        for (auto at = ring.cuts.begin(); at != ring.cuts.end(); ++at) {
            auto next = std::next(at);
            if (next == ring.cuts.end())
                next = ring.cuts.begin();
            Segment arc = RingArc(ring.curve, at->first, next == ring.cuts.begin() ? next->first + 1.0f : next->first);
            arc.id      = result.nextSegmentId++;
            arc.anchorA = at->second;
            arc.anchorB = next->second;
            arc.loopId  = ring.loopId;
            BindCurveEndpoints(arc, result.anchors);
            for (int id : ring.segments) {
                const auto* original = FindSegment(normalized.segments, id);
                if (ring.from.at(id) == arc.anchorA)
                    arc.cornerA = original->anchorA == arc.anchorA ? original->cornerA : original->cornerB;
                const int to = original->anchorA == ring.from.at(id) ? original->anchorB : original->anchorA;
                if (to == arc.anchorB)
                    arc.cornerB = original->anchorB == arc.anchorB ? original->cornerB : original->cornerA;
            }
            arcs.push_back(arc);
            result.segments.push_back(std::move(arc));
        }
        for (int id : ring.segments) {
            const auto* original = FindSegment(normalized.segments, id);
            const int   from = ring.from.at(id), to = original->anchorA == from ? original->anchorB : original->anchorA;
            const float first  = RingParameter(ring, FindAnchor(normalized.anchors, from)->point.world);
            const float last   = RingParameter(ring, FindAnchor(normalized.anchors, to)->point.world);
            const float length = from == to ? 1.0f : Wrap(last - first);
            std::vector<std::pair<float, size_t>> ordered;
            size_t                                i = 0;
            for (const auto& [t, anchor] : ring.cuts) {
                const float phase = Wrap(t - first);
                if (phase < length - 1e-5f)
                    ordered.push_back({phase, i});
                ++i;
            }
            std::sort(ordered.begin(), ordered.end());
            for (const auto& [phase, index] : ordered) {
                replacement[id].push_back({arcs[index].id, arcs[index].anchorA});
                if (auto* splitArc = FindSegment(std::span<Segment>(result.segments), arcs[index].id))
                    splitArc->sourceSegmentId = original->sourceSegmentId;
            }
            if (original->divisions) {
                std::vector<float> lengths;
                for (const auto& [segment, anchor] : replacement[id])
                    lengths.push_back(
                        PolylineLength(FindSegment(std::span<const Segment>(result.segments), segment)->renderPoints));
                const auto counts = PartitionRetopoDivisions(original->divisions, lengths, error);
                if (!error.empty())
                    return source;
                for (size_t j = 0; j < counts.size(); ++j)
                    FindSegment(std::span<Segment>(result.segments), replacement[id][j].first)->divisions = counts[j];
            }
            replaced.insert(id);
        }
    }
    auto anchorAt = [&](Ring& ring, float t) { return ring.cuts.at(InsertCut(ring, t)); };
    for (auto& [pair, band] : byPair)
        for (size_t i = 0; i < band.sites.size(); ++i) {
            if (std::any_of(band.rails.begin(), band.rails.end(),
                            [&](const auto& r) { return std::abs(r.a - band.sites[i]) < 1e-5f; }))
                continue;
            auto connection    = std::move(band.connections[i]);
            connection.id      = result.nextSegmentId++;
            connection.anchorA = anchorAt(rings[band.a], band.sites[i]);
            connection.anchorB = anchorAt(rings[band.b], MapAcross(band, band.sites[i]));
            BindCurveEndpoints(connection, result.anchors);
            result.segments.push_back(std::move(connection));
        }
    for (PendingBranchBridge& br : branchBridges) {
        Segment seg = std::move(br.segment);
        seg.id      = result.nextSegmentId++;
        seg.anchorA = anchorAt(rings[br.ringA], br.tA);
        seg.anchorB = anchorAt(rings[br.ringB], br.tB);
        BindCurveEndpoints(seg, result.anchors);
        result.segments.push_back(std::move(seg));
    }
    for (auto& face : result.faces) {
        PatchFace expanded = face;
        expanded.anchors.clear();
        expanded.segments.clear();
        expanded.cornerIndices.clear();
        for (size_t i = 0; i < face.segments.size(); ++i) {
            if (std::find(face.cornerIndices.begin(), face.cornerIndices.end(), i) != face.cornerIndices.end())
                expanded.cornerIndices.push_back(expanded.anchors.size());
            const int id = face.segments[i];
            if (!replacement.contains(id)) {
                expanded.anchors.push_back(face.anchors[i]);
                expanded.segments.push_back(id);
                continue;
            }
            auto        parts   = replacement.at(id);
            const auto& ring    = rings[ringSegment.at(id)];
            const bool  reverse = face.anchors[i] != ring.from.at(id);
            if (reverse)
                std::reverse(parts.begin(), parts.end());
            for (const auto& [segment, anchor] : parts) {
                expanded.segments.push_back(segment);
                expanded.anchors.push_back(
                    reverse ? FindSegment(std::span<const Segment>(result.segments), segment)->anchorB : anchor);
            }
        }
        face = std::move(expanded);
    }
    std::erase_if(result.segments, [&](const auto& s) { return replaced.contains(s.id); });
    result.anchorSegmentOrders = BuildRetopoAnchorSegmentOrders(result.anchors, result.segments, {});
    result.faces = BuildRetopoPatchFaces(result.anchors, result.segments, result.anchorSegmentOrders, result.faces,
                                         result.nextFaceId);
    if (embed) {
        if (!embed(result, error)) {
            if (mode == RetopoTubeGuideMode::AutoLoft && !branchBridges.empty()) {
                error.clear();
                return BuildRetopoGuideNetworkSnapshot(source, buildPaths, error, embed, mode, bands,
                                                       findAnnulusBands, {});
            }
            return source;
        }
    } else
        SplitRetopoNetworkIntersections(result, error);
    if (!error.empty())
        return source;
    removeRingInteriors();
    if (mode == RetopoTubeGuideMode::Generate)
        PreserveAuthoredGeometry(result, source);
    return result;
}
} // namespace clay::retopo
