#include "meshing/RetopoMeshing.h"

#include "tool/RetopoGeometry.h"
#include "meshing/RetopoMeshBuilder.h"
#include "tool/RetopoSurfaceProjector.h"

#include "meshing/RetopoPatchPattern.h"
#include "meshing/RetopoPatchGeometry.h"
#include "meshing/RetopoSurfaceChart.h"
#include "meshing/RetopoTopology.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace clay::retopo {
namespace {

constexpr float kRetopoMeshEpsilon = 1.0e-5f;

struct PatchRegion {
    int                 faceId = -1;
    std::vector<int>    anchors;
    std::vector<int>    segments;
    std::vector<size_t> cornerIndices;
    int                 patternIndex    = 0;
    bool                hasPoleTarget   = false;
    Vec3                poleTargetWorld = {0.0f, 0.0f, 0.0f};
};

std::vector<PatchRegion> PatchRegionsFromExplicitFaces(MeshingGuideView guides) {
    std::vector<PatchRegion> regions;
    regions.reserve(guides.faces.size());
    for (const PatchFace& face : guides.faces) {
        if (face.suppressed)
            continue;
        const bool closedStroke = face.anchors.size() == 1u && face.cornerIndices.size() == 1u;
        if (face.anchors.empty() || face.segments.size() != face.anchors.size() ||
            (face.cornerIndices.size() < 2u && !closedStroke)) {
            continue;
        }

        PatchRegion region;
        region.faceId          = face.id;
        region.anchors         = face.anchors;
        region.segments        = face.segments;
        region.cornerIndices   = face.cornerIndices;
        region.patternIndex    = face.patternIndex;
        region.hasPoleTarget   = face.hasPoleTarget;
        region.poleTargetWorld = face.poleTargetWorld;
        regions.push_back(std::move(region));
    }
    return regions;
}

size_t NextBoundaryIndex(size_t index, size_t count) {
    return count == 0u ? 0u : (index + 1u) % count;
}

float EffectiveEdgeLength(const RetopoMeshSettings& settings) {
    return std::max(settings.edgeLength, kRetopoMeshEpsilon);
}

struct AdaptiveSegmentProfile {
    std::vector<double> arcLengths;
    std::vector<double> cumulativeDensity;
    double              totalLength  = 0.0;
    double              totalDensity = 0.0;

    bool Valid() const {
        return arcLengths.size() >= 2u && cumulativeDensity.size() == arcLengths.size() && totalLength > 1.0e-7 &&
               totalDensity > 1.0e-7;
    }

    float ArcFractionForDensityFraction(double u) const {
        if (!Valid())
            return static_cast<float>(std::clamp(u, 0.0, 1.0));
        if (u <= 0.0)
            return 0.0f;
        if (u >= 1.0)
            return 1.0f;
        const double target = u * totalDensity;
        const auto   it     = std::lower_bound(cumulativeDensity.begin(), cumulativeDensity.end(), target);
        if (it == cumulativeDensity.begin())
            return 0.0f;
        if (it == cumulativeDensity.end())
            return 1.0f;
        const size_t hi   = static_cast<size_t>(std::distance(cumulativeDensity.begin(), it));
        const size_t lo   = hi - 1u;
        const double d0   = cumulativeDensity[lo];
        const double d1   = cumulativeDensity[hi];
        const double span = d1 - d0;
        const double frac = span > 1.0e-12 ? std::clamp((target - d0) / span, 0.0, 1.0) : 0.0;
        const double arc  = arcLengths[lo] + (arcLengths[hi] - arcLengths[lo]) * frac;
        return static_cast<float>(std::clamp(arc / totalLength, 0.0, 1.0));
    }
};

AdaptiveSegmentProfile BuildAdaptiveSegmentProfile(const Segment& segment, const RetopoMeshSettings& settings) {
    AdaptiveSegmentProfile profile;
    const auto&            pts = segment.renderPoints;
    const size_t           n   = pts.size();
    if (n < 2u)
        return profile;

    profile.arcLengths.assign(n, 0.0);
    std::vector<double> segLens(n - 1u, 0.0);
    for (size_t i = 0; i + 1u < n; ++i) {
        const double len           = static_cast<double>(Distance(pts[i], pts[i + 1u]));
        segLens[i]                 = len;
        profile.arcLengths[i + 1u] = profile.arcLengths[i] + len;
    }
    profile.totalLength = profile.arcLengths.back();
    if (profile.totalLength <= 1.0e-7)
        return profile;

    std::vector<Vec3> normals(n, {0.0f, 0.0f, 0.0f});
    std::vector<bool> hasNormal(n, false);
    const bool        directControls = segment.controls.size() == n;
    for (size_t i = 0; i < n; ++i) {
        SurfacePoint frame;
        if (directControls) {
            frame = segment.controls[i];
        } else {
            const float t = static_cast<float>(profile.arcLengths[i] / profile.totalLength);
            frame         = SampleSurfaceControlFrame(segment.controls, t);
        }
        if (frame.hasNormal && frame.normal.LengthSq() > 1.0e-12f) {
            normals[i]   = frame.normal.Normalized();
            hasNormal[i] = true;
        }
    }

    auto angleBetween = [](Vec3 a, Vec3 b) -> double {
        const float la = a.LengthSq();
        const float lb = b.LengthSq();
        if (la <= 1.0e-12f || lb <= 1.0e-12f)
            return 0.0;
        const double dot =
            std::clamp(static_cast<double>(a.Dot(b)) / std::sqrt(static_cast<double>(la) * lb), -1.0, 1.0);
        return std::acos(dot);
    };

    const bool          closed = segment.closed || segment.anchorA == segment.anchorB;
    std::vector<double> kappa(n, 0.0);
    if (n == 2u) {
        const double normTurn = (hasNormal[0] && hasNormal[1]) ? angleBetween(normals[0], normals[1]) : 0.0;
        const double k        = normTurn / profile.totalLength;
        kappa[0]              = k;
        kappa[1]              = k;
    } else {
        for (size_t i = 1u; i + 1u < n; ++i) {
            const Vec3   d0   = pts[i] - pts[i - 1u];
            const Vec3   d1   = pts[i + 1u] - pts[i];
            const double ds   = 0.5 * (segLens[i - 1u] + segLens[i]);
            const double kGeo = ds > 1.0e-7 ? angleBetween(d0, d1) / ds : 0.0;
            double       kNrm = 0.0;
            if (hasNormal[i - 1u] && hasNormal[i + 1u] && (segLens[i - 1u] + segLens[i]) > 1.0e-7) {
                kNrm = angleBetween(normals[i - 1u], normals[i + 1u]) / (segLens[i - 1u] + segLens[i]);
            }
            kappa[i] = std::max(kGeo, 0.5 * kNrm);
        }
        if (closed && n >= 3u) {
            const size_t lastPrev = DistanceSq(pts.front(), pts.back()) <= 1.0e-10f ? (n - 2u) : (n - 1u);
            const Vec3   d0       = pts[0] - pts[lastPrev];
            const Vec3   d1       = pts[1] - pts[0];
            const double l0       = static_cast<double>(d0.Length());
            const double l1       = segLens[0];
            const double ds       = 0.5 * (l0 + l1);
            const double kGeo     = ds > 1.0e-7 ? angleBetween(d0, d1) / ds : 0.0;
            double       kNrm     = 0.0;
            if (hasNormal[lastPrev] && hasNormal[1] && (l0 + l1) > 1.0e-7)
                kNrm = angleBetween(normals[lastPrev], normals[1]) / (l0 + l1);
            kappa[0]      = std::max(kGeo, 0.5 * kNrm);
            kappa[n - 1u] = kappa[0];
        } else {
            kappa[0]      = kappa[1];
            kappa[n - 1u] = kappa[n - 2u];
        }
        for (int pass = 0; pass < 4; ++pass) {
            std::vector<double> smoothed = kappa;
            for (size_t i = 1u; i + 1u < n; ++i)
                smoothed[i] = 0.25 * kappa[i - 1u] + 0.5 * kappa[i] + 0.25 * kappa[i + 1u];
            if (closed && n >= 3u) {
                const size_t lastPrev = DistanceSq(pts.front(), pts.back()) <= 1.0e-10f ? (n - 2u) : (n - 1u);
                smoothed[0]           = 0.25 * kappa[lastPrev] + 0.5 * kappa[0] + 0.25 * kappa[1];
                smoothed[n - 1u]      = smoothed[0];
            } else {
                smoothed[0]      = 0.5 * kappa[0] + 0.5 * kappa[1];
                smoothed[n - 1u] = 0.5 * kappa[n - 1u] + 0.5 * kappa[n - 2u];
            }
            kappa = std::move(smoothed);
        }
    }

    double weightedKappaSum = 0.0;
    for (size_t i = 0; i + 1u < n; ++i)
        weightedKappaSum += 0.5 * (kappa[i] + kappa[i + 1u]) * segLens[i];
    const double meanKappa = weightedKappaSum / profile.totalLength;

    const double     eps        = std::max(static_cast<double>(settings.surfaceError), 1.0e-6);
    const double     baseEdge   = static_cast<double>(EffectiveEdgeLength(settings));
    const double     minEdge    = settings.minEdgeLength > 0.0f
                                      ? static_cast<double>(settings.minEdgeLength)
                                      : std::max(1.5 * eps, 0.12 * baseEdge);
    const double     rawMaxEdge = settings.maxEdgeLength > 0.0f
                                      ? static_cast<double>(settings.maxEdgeLength)
                                      : std::max(25.0 * eps, 1.5 * baseEdge);
    const double     maxEdge    = std::max(rawMaxEdge, minEdge);
    constexpr double kMaxTurn   = 0.7853981633974483;

    const double hSag = meanKappa > 1.0e-6 ? std::sqrt(8.0 * eps / meanKappa) : maxEdge;
    const double hAng = meanKappa > 1.0e-6 ? (kMaxTurn / meanKappa) : maxEdge;
    const double hSeg = std::clamp(std::min(hSag, hAng), minEdge, maxEdge);

    profile.cumulativeDensity.assign(n, 0.0);
    for (size_t i = 0; i + 1u < n; ++i)
        profile.cumulativeDensity[i + 1u] = profile.cumulativeDensity[i] + segLens[i] / hSeg;
    profile.totalDensity = profile.cumulativeDensity.back();
    return profile;
}

double DensityDivisionTarget(const Segment& segment, const RetopoMeshSettings& settings) {
    const float length = std::max(PolylineLength(segment.renderPoints), kRetopoMeshEpsilon);
    if (segment.divisions > 0)
        return segment.divisions;
    if (settings.resolutionMode == RetopoResolutionMode::AdaptiveError) {
        const AdaptiveSegmentProfile profile = BuildAdaptiveSegmentProfile(segment, settings);
        if (profile.Valid() && std::isfinite(profile.totalDensity))
            return std::clamp(profile.totalDensity, 0.0, 4096.0);
    }
    const double divisions = static_cast<double>(length) / EffectiveEdgeLength(settings);
    if (!std::isfinite(divisions))
        return 4096;
    return std::clamp(divisions, 0.0, 4096.0);
}

int DensityDivisionCount(const Segment& segment, const RetopoMeshSettings& settings) {
    return static_cast<int>(std::clamp(std::round(DensityDivisionTarget(segment, settings)), 1.0, 4096.0));
}

RetopoMeshVertexBinding BindingForSegmentSample(const Segment& segment, const SurfacePoint& sample, float t) {
    RetopoMeshVertexBinding binding;
    if (!segment.boundary)
        return binding;

    if (sample.boundaryVertex.IsValid()) {
        binding.existingVertex = sample.boundaryVertex;
    } else if (sample.boundaryEdge.IsValid()) {
        binding.boundaryEdge  = sample.boundaryEdge;
        binding.boundaryEdgeT = sample.boundaryEdgeT;
    } else if (segment.boundaryEdge.IsValid()) {
        binding.boundaryEdge  = segment.boundaryEdge;
        binding.boundaryEdgeT = segment.boundaryT0 + (segment.boundaryT1 - segment.boundaryT0) * RetopoClamp01(t);
    }
    return binding;
}

RetopoSegmentSample MakeSegmentSample(const Segment& segment, SurfacePoint point, float t, bool fixedBoundary) {
    RetopoSegmentSample sample;
    sample.point   = point;
    sample.binding = BindingForSegmentSample(segment, sample.point, t);
    sample.locked  = fixedBoundary || sample.binding.existingVertex.IsValid();
    return sample;
}

RetopoSegmentSamplePlan BuildSegmentSamplePlan(const Segment& segment, const RetopoMeshSettings& settings,
                                               std::optional<int> divisionOverride = std::nullopt) {
    RetopoSegmentSamplePlan plan;
    plan.segmentId = segment.id;
    if (!SegmentRenderable(segment))
        return plan;

    if (const std::optional<int> fixedDivisions = FixedBoundaryDivisionCount(segment)) {
        const int divisions = std::max(1, *fixedDivisions);
        plan.samples.reserve(static_cast<size_t>(divisions) + 1u);
        for (int i = 0; i <= divisions; ++i) {
            const float  t = static_cast<float>(i) / static_cast<float>(divisions);
            SurfacePoint point =
                segment.controls[static_cast<size_t>(std::min(i, static_cast<int>(segment.controls.size()) - 1))];
            plan.samples.push_back(MakeSegmentSample(segment, point, t, true));
        }
        return plan;
    }

    const int divisions = std::max(1, divisionOverride.value_or(DensityDivisionCount(segment, settings)));
    plan.samples.reserve(static_cast<size_t>(divisions) + 1u);
    for (int i = 0; i <= divisions; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(divisions);
        plan.samples.push_back(MakeSegmentSample(segment, SampleSegmentSurfacePoint(segment, t), t, false));
    }
    return plan;
}

struct SegmentDivisionState {
    int    divisions = 1;
    bool   fixed     = false;
    int    minimum   = 1;
    double desired   = 1;
};

std::unordered_map<int, SegmentDivisionState> BuildInitialDivisionStates(MeshingGuideView          guides,
                                                                         const RetopoMeshSettings& settings) {
    std::unordered_map<int, SegmentDivisionState> states;
    states.reserve(guides.segments.size());
    for (const Segment& segment : guides.segments) {
        if (!SegmentRenderable(segment))
            continue;

        SegmentDivisionState state;
        state.desired = DensityDivisionTarget(segment, settings);
        if (const std::optional<int> fixedDivisions = FixedBoundaryDivisionCount(segment)) {
            state.divisions = std::max(1, *fixedDivisions);
            state.fixed     = true;
        } else if (segment.divisions > 0) {
            state.divisions = segment.divisions;
            state.fixed     = true;
        } else {
            state.minimum   = segment.anchorA == segment.anchorB ? 4 : 1;
            state.divisions = std::max(state.minimum, DensityDivisionCount(segment, settings));
        }
        states.emplace(segment.id, state);
    }
    return states;
}

void EqualizeQuadFlowDivisions(const std::vector<PatchRegion>&                regions,
                               std::unordered_map<int, SegmentDivisionState>& states) {
    struct LogicalSide {
        std::vector<int> segments;
    };
    struct QuadSides {
        std::array<int, 4> sideIds{};
    };

    std::map<std::vector<int>, int> sideLookup;
    std::vector<LogicalSide>        sides;
    std::vector<QuadSides>          quads;

    auto internSide = [&](std::vector<int> segs) -> int {
        std::vector<int> key = segs;
        std::sort(key.begin(), key.end());
        const auto [it, inserted] = sideLookup.emplace(std::move(key), static_cast<int>(sides.size()));
        if (inserted)
            sides.push_back({std::move(segs)});
        return it->second;
    };

    for (const PatchRegion& region : regions) {
        if (region.cornerIndices.size() != 4u || region.segments.empty())
            continue;
        std::array<std::vector<int>, 4> sideSegs;
        std::unordered_set<int>         seenInPatch;
        bool                            valid = true;
        const size_t                    count = region.segments.size();
        for (size_t k = 0; k < 4u && valid; ++k) {
            const size_t start = region.cornerIndices[k];
            const size_t end   = region.cornerIndices[(k + 1u) % 4u];
            if (start >= count || end >= count) {
                valid = false;
                break;
            }
            for (size_t i = start;; i = NextBoundaryIndex(i, count)) {
                const int segId = region.segments[i];
                if (states.find(segId) == states.end() || !seenInPatch.insert(segId).second) {
                    valid = false;
                    break;
                }
                sideSegs[k].push_back(segId);
                if (NextBoundaryIndex(i, count) == end)
                    break;
            }
            if (sideSegs[k].empty())
                valid = false;
        }
        if (!valid)
            continue;
        QuadSides quad;
        for (size_t k = 0; k < 4u; ++k)
            quad.sideIds[k] = internSide(std::move(sideSegs[k]));
        quads.push_back(quad);
    }

    if (quads.empty())
        return;

    std::vector<int> parent(sides.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto findRoot = [&](int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x         = parent[x];
        }
        return x;
    };
    auto unite = [&](int a, int b) {
        a = findRoot(a);
        b = findRoot(b);
        if (a != b)
            parent[a] = b;
    };

    for (const QuadSides& q : quads) {
        unite(q.sideIds[0], q.sideIds[2]);
        unite(q.sideIds[1], q.sideIds[3]);
    }

    std::map<int, std::vector<int>> bands;
    for (int i = 0; i < static_cast<int>(sides.size()); ++i)
        bands[findRoot(i)].push_back(i);

    constexpr double kMaxCompatibleTaperRatio = 2.5;
    for (const auto& [bandRoot, sideIndices] : bands) {
        (void)bandRoot;
        if (sideIndices.size() < 2u)
            continue;

        std::unordered_set<int> bandSegments;
        bool                    segmentOverlap = false;
        for (int sIdx : sideIndices) {
            for (int segId : sides[sIdx].segments) {
                if (!bandSegments.insert(segId).second) {
                    segmentOverlap = true;
                    break;
                }
            }
            if (segmentOverlap)
                break;
        }
        if (segmentOverlap)
            continue;

        bool   anyFixed         = false;
        int    maxMinTotal      = 1;
        double minDesired       = std::numeric_limits<double>::infinity();
        double maxDesired       = 0.0;
        double desiredSumAcross = 0.0;

        for (int sIdx : sideIndices) {
            int    minTotal   = 0;
            double desiredSum = 0.0;
            for (int segId : sides[sIdx].segments) {
                const SegmentDivisionState& st = states.at(segId);
                if (st.fixed) {
                    anyFixed = true;
                    break;
                }
                desiredSum += std::max(st.desired, static_cast<double>(st.minimum));
                minTotal += st.minimum;
            }
            if (anyFixed)
                break;
            maxMinTotal = std::max(maxMinTotal, minTotal);
            minDesired  = std::min(minDesired, desiredSum);
            maxDesired  = std::max(maxDesired, desiredSum);
            desiredSumAcross += desiredSum;
        }
        if (anyFixed)
            continue;
        if (maxDesired > std::max(minDesired, 0.25) * kMaxCompatibleTaperRatio)
            continue;

        const double avgDesired = desiredSumAcross / static_cast<double>(sideIndices.size());
        const int    target     = std::clamp(static_cast<int>(std::round(avgDesired)), maxMinTotal, 4096);

        for (int sIdx : sideIndices) {
            const auto& unfixed    = sides[sIdx].segments;
            int         unfixedMin = 0;
            for (int segId : unfixed)
                unfixedMin += states.at(segId).minimum;
            if (unfixed.empty() || target < unfixedMin)
                continue;

            if (unfixed.size() == 1u) {
                states.at(unfixed.front()).divisions = target;
                continue;
            }

            double weightSum = 0.0;
            for (int segId : unfixed)
                weightSum += std::max(states.at(segId).desired, 1e-4);

            std::vector<int>    assigned(unfixed.size(), 0);
            std::vector<double> remainders(unfixed.size(), 0.0);
            int                 assignedSum = 0;
            const int           extra       = target - unfixedMin;
            for (size_t i = 0; i < unfixed.size(); ++i) {
                const SegmentDivisionState& st    = states.at(unfixed[i]);
                const double                share = (std::max(st.desired, 1e-4) / weightSum) * extra;
                const int                   add   = static_cast<int>(std::floor(share));
                assigned[i]                       = st.minimum + add;
                remainders[i]                     = share - static_cast<double>(add);
                assignedSum += assigned[i];
            }
            std::vector<size_t> order(unfixed.size());
            std::iota(order.begin(), order.end(), 0);
            std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
                if (remainders[a] != remainders[b])
                    return remainders[a] > remainders[b];
                return unfixed[a] < unfixed[b];
            });
            for (size_t i = 0; assignedSum < target && i < order.size(); ++i) {
                ++assigned[order[i]];
                ++assignedSum;
            }
            for (size_t i = 0; i < unfixed.size(); ++i)
                states.at(unfixed[i]).divisions = assigned[i];
        }
    }
}

bool ReconcilePatchParity(const std::vector<PatchRegion>&                regions,
                          std::unordered_map<int, SegmentDivisionState>& states,
                          std::vector<bool>*                             regionParityOk = nullptr) {
    const int outside = static_cast<int>(regions.size());
    for (const auto& region : regions)
        if (region.cornerIndices.size() == 2u) {
            for (int segment : region.segments) {
                const auto found = states.find(segment);
                if (found == states.end() || found->second.fixed)
                    continue;
                found->second.minimum   = std::max(2, found->second.minimum);
                found->second.divisions = std::max(found->second.minimum, found->second.divisions);
            }
        }
    std::map<int, std::vector<int>> incident;
    std::vector<int>                parity(regions.size() + 1u, 0);
    for (int i = 0; i < outside; ++i) {
        for (int segment : regions[i].segments) {
            const auto state = states.find(segment);
            if (state == states.end())
                continue;
            parity[i] ^= state->second.divisions % 2;
            incident[segment].push_back(i);
        }
    }
    struct Arc {
        int    segment, a, b, step;
        double cost;
    };
    std::vector<Arc> arcs;
    for (const auto& [segment, patches] : incident) {
        const auto& state = states.at(segment);
        if (state.fixed || patches.empty() || patches.size() > 2u)
            continue;
        const double desired = state.desired;
        const int    step =
            state.divisions > state.minimum && (state.divisions >= 4096 || desired < state.divisions) ? -1 : 1;
        const double cost = std::abs(state.divisions + step - desired) - std::abs(state.divisions - desired);
        arcs.push_back({segment, patches[0], patches.size() == 2u ? patches[1] : outside, step, cost});
    }
    std::sort(arcs.begin(), arcs.end(),
              [](const Arc& a, const Arc& b) { return a.cost != b.cost ? a.cost < b.cost : a.segment < b.segment; });
    std::vector<int> component(regions.size() + 1u);
    std::iota(component.begin(), component.end(), 0);
    auto root = [&](int node) {
        while (component[node] != node) {
            component[node] = component[component[node]];
            node            = component[node];
        }
        return node;
    };
    std::vector<std::vector<std::pair<int, size_t>>> tree(regions.size() + 1u);
    for (size_t i = 0; i < arcs.size(); ++i) {
        const int a = root(arcs[i].a), b = root(arcs[i].b);
        if (a == b)
            continue;
        component[a] = b;
        tree[arcs[i].a].push_back({arcs[i].b, i});
        tree[arcs[i].b].push_back({arcs[i].a, i});
    }
    std::vector<int>    parent(regions.size() + 1u, -1);
    std::vector<size_t> parentArc(regions.size() + 1u);
    for (int pass = 0; pass <= outside; ++pass) {
        const int start = pass == 0 ? outside : pass - 1;
        if (parent[start] >= 0)
            continue;
        parent[start]          = start;
        std::vector<int> order = {start};
        int              total = 0;
        for (size_t i = 0; i < order.size(); ++i) {
            const int node = order[i];
            total ^= parity[node];
            for (auto [neighbor, arc] : tree[node])
                if (parent[neighbor] < 0) {
                    parent[neighbor]    = node;
                    parentArc[neighbor] = arc;
                    order.push_back(neighbor);
                }
        }
        if (start != outside && total != 0)
            continue;
        for (size_t i = order.size(); i > 1u; --i) {
            const int node = order[i - 1];
            if (!parity[node])
                continue;
            const Arc& arc = arcs[parentArc[node]];
            states.at(arc.segment).divisions += arc.step;
            parity[node] = 0;
            parity[parent[node]] ^= 1;
        }
    }
    bool allOk = true;
    bool anyOk = false;
    if (regionParityOk)
        regionParityOk->assign(regions.size(), true);
    for (size_t i = 0; i < regions.size(); ++i) {
        int perimeter = 0;
        for (int id : regions[i].segments)
            perimeter += states.at(id).divisions;
        if (perimeter % 2) {
            allOk = false;
            if (regionParityOk)
                (*regionParityOk)[i] = false;
        } else {
            anyOk = true;
        }
    }
    return regionParityOk ? anyOk : allOk;
}

std::vector<int> BoundaryChainSamples(RetopoMeshBuilder& builder, const PatchRegion& region, size_t start, size_t end) {
    std::vector<int> chain;
    const size_t     count = region.segments.size();
    if (!count || start >= count || end >= count)
        return chain;
    for (size_t i = start;; i = NextBoundaryIndex(i, count)) {
        auto samples = builder.SegmentSamples(region.segments[i], region.anchors[i]);
        if (samples.size() < 2u)
            return {};
        if (!chain.empty())
            samples.erase(samples.begin());
        chain.insert(chain.end(), samples.begin(), samples.end());
        if (NextBoundaryIndex(i, count) == end)
            break;
    }
    return chain;
}

bool BuildPatternPatch(RetopoMeshBuildResult& result, RetopoMeshBuilder& builder,
                       RetopoSurfaceProjector::PatchChartBatch& chartBatch, const PatchRegion& region,
                       const RetopoMeshSettings& settings, std::string& error,
                       std::vector<RetopoFittingDomain>& domains, bool& canRefine, bool& exterior) {
    canRefine = false;
    exterior  = false;
    std::vector<std::vector<int>> sides;
    std::vector<int>              counts;
    std::set<int>                 boundaryVertices;
    if (region.cornerIndices.size() == 1u && region.segments.size() == 1u) {
        const auto loop = builder.SegmentSamples(region.segments.front(), region.anchors.front());
        if (loop.size() < 5u || loop.front() != loop.back()) {
            error = "A closed Retopo stroke needs at least four boundary samples.";
            return false;
        }
        const size_t edges = loop.size() - 1u;
        for (size_t k = 0; k < 4; ++k) {
            const size_t first = k * edges / 4u, last = (k + 1u) * edges / 4u;
            sides.emplace_back(loop.begin() + static_cast<std::ptrdiff_t>(first),
                               loop.begin() + static_cast<std::ptrdiff_t>(last + 1u));
        }
    } else {
        for (size_t k = 0; k < region.cornerIndices.size(); ++k) {
            auto side = BoundaryChainSamples(builder, region, region.cornerIndices[k],
                                             region.cornerIndices[(k + 1) % region.cornerIndices.size()]);
            if (side.size() < 2u) {
                error = "Retopo patch has an incomplete boundary.";
                return false;
            }
            sides.push_back(std::move(side));
        }
    }
    if (sides.size() == 2u) {
        std::vector<std::vector<int>> expanded;
        auto                          split = [&](const std::vector<int>& side, size_t parts) {
            const size_t edges = side.size() - 1u;
            for (size_t k = 0; k < parts; ++k) {
                const size_t first = k * edges / parts, last = (k + 1u) * edges / parts;
                expanded.emplace_back(side.begin() + static_cast<std::ptrdiff_t>(first),
                                      side.begin() + static_cast<std::ptrdiff_t>(last + 1u));
            }
        };
        if (sides[0].size() >= 3u && sides[1].size() >= 3u) {
            split(sides[0], 2u);
            split(sides[1], 2u);
        } else if (sides[0].size() == 2u && sides[1].size() >= 4u) {
            split(sides[0], 1u);
            split(sides[1], 3u);
        } else if (sides[1].size() == 2u && sides[0].size() >= 4u) {
            split(sides[0], 3u);
            split(sides[1], 1u);
        } else {
            error = "A two-curve Retopo patch needs at least four boundary samples. Decrease Spacing or split a "
                    "boundary edge.";
            return false;
        }
        sides = std::move(expanded);
    }
    for (const auto& side : sides) {
        for (size_t j = 0; j + 1 < side.size(); ++j)
            if (!boundaryVertices.insert(side[j]).second) {
                error = "Retopo patch boundary is not a simple loop. Split it with another guide.";
                return false;
            }
        counts.push_back(static_cast<int>(side.size()) - 1);
    }
    RetopoSurfaceChart        chart;
    std::vector<SurfacePoint> chartBoundary;
    for (const auto& side : sides)
        for (size_t j = 0; j + 1u < side.size(); ++j)
            chartBoundary.push_back(builder.SurfacePointAt(side[j]));
    if (!chartBatch.BuildPatchChart(chartBoundary, chart, error)) {
        if (region.segments.size() > 1u) {
            std::vector<SurfacePoint> trail;
            const size_t              first = region.cornerIndices.empty() ? 0u : region.cornerIndices.front();
            for (size_t k = 0; k < region.segments.size(); ++k) {
                const size_t at    = (first + k) % region.segments.size();
                const auto*  curve = builder.GuideSegment(region.segments[at]);
                if (!curve || curve->renderPoints.size() < 2u || curve->controls.empty()) {
                    trail.clear();
                    break;
                }
                std::vector<SurfacePoint> directed;
                const float               length   = PolylineLength(curve->renderPoints);
                float                     distance = 0;
                for (size_t j = 0; j < curve->renderPoints.size(); ++j) {
                    if (j)
                        distance += Distance(curve->renderPoints[j - 1u], curve->renderPoints[j]);
                    auto p  = curve->controls.size() == curve->renderPoints.size()
                                  ? curve->controls[j]
                                  : SampleSurfaceControlFrame(curve->controls, length > 0 ? distance / length : 0);
                    p.world = curve->renderPoints[j];
                    directed.push_back(std::move(p));
                }
                if (curve->anchorA != region.anchors[at])
                    std::reverse(directed.begin(), directed.end());
                trail.insert(trail.end(), directed.begin(), directed.end() - 1);
            }
            RetopoSurfaceChart ownership;
            std::string        why;
            const bool         proved = !trail.empty() && chartBatch.BuildPatchChart(trail, ownership, why, false);
            if (proved && ownership.SourceBoundaryOrientation() < 0)
                exterior = true;
        }
        return false;
    }
    if (region.segments.size() > 1u && chart.SourceBoundaryOrientation() < 0) {
        exterior = true;
        return false;
    }
    std::vector<std::vector<int>> faces;
    std::string                   patternError;
    size_t                        fittingWork         = 0;
    size_t                        remainingTrialMoves = 65536u;
    bool                          fitted              = false;
    RetopoFittingDomain           domain;

    int perimeter = 0;
    for (int c : counts)
        perimeter += c;

    if (counts.size() > 6u && (perimeter % 2) == 0) {
        std::vector<std::vector<RetopoUV>> sideUVs(sides.size());
        size_t                             g = 0;
        for (size_t k = 0; k < sides.size(); ++k) {
            sideUVs[k].reserve(sides[k].size());
            for (size_t j = 0; j + 1u < sides[k].size(); ++j)
                sideUVs[k].push_back(chart.GuideUV(g++));
        }
        for (size_t k = 0; k < sides.size(); ++k)
            sideUVs[k].push_back(sideUVs[(k + 1u) % sides.size()].front());

        const size_t                     startVertices = builder.VertexCount();
        std::vector<std::vector<int>>    allFaces;
        std::vector<RetopoFittingDomain> subDomains;

        std::function<bool(const std::vector<std::vector<int>>&, const std::vector<std::vector<RetopoUV>>&)>
            fitSubPolygon = [&](const std::vector<std::vector<int>>&      subSides,
                                const std::vector<std::vector<RetopoUV>>& subSideUVs) -> bool {
            const size_t k = subSides.size();
            if (k <= 6u) {
                std::vector<int>      subCounts;
                std::vector<RetopoUV> flatUVs;
                for (size_t s = 0; s < k; ++s) {
                    subCounts.push_back(static_cast<int>(subSides[s].size()) - 1);
                    for (size_t j = 0; j + 1u < subSides[s].size(); ++j)
                        flatUVs.push_back(subSideUVs[s][j]);
                }
                std::vector<std::vector<int>> subFaces;
                RetopoFittingDomain           subDomain;
                std::string                   subPatternErr;
                bool                          subFitted = false;
                VisitRetopoPatchPatterns(
                    subCounts,
                    [&](const auto& pattern) {
                        if (fittingWork + static_cast<size_t>(pattern.vertexCount) > 500000u)
                            return true;
                        fittingWork += static_cast<size_t>(pattern.vertexCount);
                        std::string candErr;
                        subFitted = FitRetopoPatchGeometry(pattern, subSides, builder, chart, subFaces, candErr,
                                                           remainingTrialMoves, settings.relaxIterations,
                                                           settings.relaxStrength, &subDomain, flatUVs);
                        return subFitted;
                    },
                    subPatternErr);
                if (!subFitted)
                    return false;
                subDomain.chart = chart;
                subDomains.push_back(std::move(subDomain));
                allFaces.insert(allFaces.end(), subFaces.begin(), subFaces.end());
                return true;
            }

            size_t bestI = 0, bestSpan = 3u;
            double bestDistSq = std::numeric_limits<double>::max();
            bool   foundChord = false;
            for (size_t span : {size_t{3u}, size_t{4u}}) {
                if (k - span + 2u < 3u)
                    continue;
                for (size_t i = 0; i < k; ++i) {
                    const size_t   j   = (i + span) % k;
                    const RetopoUV uvA = subSideUVs[i].front();
                    const RetopoUV uvB = subSideUVs[j].front();
                    const RetopoUV mid = {(uvA[0] + uvB[0]) * 0.5, (uvA[1] + uvB[1]) * 0.5};
                    if (!chart.Evaluate(mid))
                        continue;
                    const double dx = uvB[0] - uvA[0];
                    const double dy = uvB[1] - uvA[1];
                    const double d2 = dx * dx + dy * dy;
                    if (d2 < bestDistSq) {
                        bestDistSq = d2;
                        bestI      = i;
                        bestSpan   = span;
                        foundChord = true;
                    }
                }
            }
            if (!foundChord)
                return false;

            const size_t   j       = (bestI + bestSpan) % k;
            const int      vStart  = subSides[bestI].front();
            const int      vEnd    = subSides[j].front();
            const RetopoUV uvStart = subSideUVs[bestI].front();
            const RetopoUV uvEnd   = subSideUVs[j].front();
            int            arcSumA = 0;
            for (size_t s = 0; s < bestSpan; ++s)
                arcSumA += static_cast<int>(subSides[(bestI + s) % k].size()) - 1;
            const float chordWorldLen = Distance(builder.Vertices()[static_cast<size_t>(vStart)],
                builder.Vertices()[static_cast<size_t>(vEnd)]);
            int chordDivs =
                std::max(1, static_cast<int>(std::round(chordWorldLen / std::max(settings.edgeLength, 1e-4f))));
            if (((arcSumA + chordDivs) % 2) != 0)
                ++chordDivs;

            std::vector<int>      chordVerts;
            std::vector<RetopoUV> chordUVs;
            chordVerts.reserve(static_cast<size_t>(chordDivs) + 1u);
            chordUVs.reserve(static_cast<size_t>(chordDivs) + 1u);
            chordVerts.push_back(vStart);
            chordUVs.push_back(uvStart);
            for (int step = 1; step < chordDivs; ++step) {
                const double   t  = static_cast<double>(step) / static_cast<double>(chordDivs);
                const RetopoUV uv = {uvStart[0] + (uvEnd[0] - uvStart[0]) * t,
                                     uvStart[1] + (uvEnd[1] - uvStart[1]) * t};
                const auto     pt = chart.Evaluate(uv);
                if (!pt)
                    return false;
                chordVerts.push_back(builder.ProjectedInteriorVertex(pt->point));
                chordUVs.push_back(uv);
            }
            chordVerts.push_back(vEnd);
            chordUVs.push_back(uvEnd);

            std::vector<std::vector<int>>      sidesA, sidesB;
            std::vector<std::vector<RetopoUV>> uvsA, uvsB;
            for (size_t s = 0; s < bestSpan; ++s) {
                sidesA.push_back(subSides[(bestI + s) % k]);
                uvsA.push_back(subSideUVs[(bestI + s) % k]);
            }
            std::vector<int>      revChordVerts(chordVerts.rbegin(), chordVerts.rend());
            std::vector<RetopoUV> revChordUVs(chordUVs.rbegin(), chordUVs.rend());
            sidesA.push_back(std::move(revChordVerts));
            uvsA.push_back(std::move(revChordUVs));

            sidesB.push_back(std::move(chordVerts));
            uvsB.push_back(std::move(chordUVs));
            for (size_t s = bestSpan; s < k; ++s) {
                sidesB.push_back(subSides[(bestI + s) % k]);
                uvsB.push_back(subSideUVs[(bestI + s) % k]);
            }
            return fitSubPolygon(sidesA, uvsA) && fitSubPolygon(sidesB, uvsB);
        };

        if (fitSubPolygon(sides, sideUVs)) {
            error.clear();
            for (auto& sd : subDomains)
                domains.push_back(std::move(sd));
            result.faces.insert(result.faces.end(), allFaces.begin(), allFaces.end());
            return true;
        }
        builder.TruncateVertices(startVertices);
    }

    const std::optional<Vec3> softPoleTarget =
        region.hasPoleTarget ? std::optional<Vec3>(region.poleTargetWorld) : std::nullopt;

    if (region.patternIndex > 0) {
        std::vector<RetopoPatchPattern> candidates;
        VisitRetopoPatchPatterns(
            counts,
            [&](const auto& pattern) {
                candidates.push_back(pattern);
                return candidates.size() >= 32u;
            },
            patternError);
        if (!candidates.empty()) {
            const size_t offset = static_cast<size_t>(region.patternIndex) % candidates.size();
            for (size_t i = 0; i < candidates.size() && !fitted; ++i) {
                const auto& pattern = candidates[(offset + i) % candidates.size()];
                if (fittingWork + static_cast<size_t>(pattern.vertexCount) > 500000u)
                    break;
                fittingWork += static_cast<size_t>(pattern.vertexCount);
                std::string candidateError;
                fitted = FitRetopoPatchGeometry(pattern, sides, builder, chart, faces, candidateError,
                                                remainingTrialMoves, settings.relaxIterations, settings.relaxStrength,
                                                &domain, {}, softPoleTarget);
                if (!fitted && error.empty())
                    error = candidateError;
            }
        }
    } else {
        VisitRetopoPatchPatterns(
            counts,
            [&](const auto& pattern) {
                if (fittingWork + static_cast<size_t>(pattern.vertexCount) > 500000u)
                    return true;
                fittingWork += static_cast<size_t>(pattern.vertexCount);

                std::string candidateError;
                fitted = FitRetopoPatchGeometry(pattern, sides, builder, chart, faces, candidateError,
                                                remainingTrialMoves, settings.relaxIterations, settings.relaxStrength,
                                                &domain, {}, softPoleTarget);

                if (!fitted && error.empty())
                    error = candidateError;
                return fitted;
            },
            patternError);
    }
    if (!fitted) {
        canRefine = patternError.empty();
        if (!patternError.empty())
            error = patternError;
        return false;
    }
    error.clear();
    domain.chart = std::move(chart);
    domains.push_back(std::move(domain));
    result.faces.insert(result.faces.end(), faces.begin(), faces.end());
    return true;
}

Vec3 PreviewVertex(const RetopoMeshBuilder& builder, int index) {
    if (index < 0 || static_cast<size_t>(index) >= builder.Vertices().size()) {
        return {};
    }
    return builder.Vertices()[static_cast<size_t>(index)];
}

void AppendPreviewForFace(RetopoMeshBuildResult& result, const RetopoMeshBuilder& builder, const std::vector<int>& face,
                          int patchId) {
    if (face.size() < 3u)
        return;

    const Vec3 p0 = PreviewVertex(builder, face[0]);
    for (size_t i = 1; i + 1u < face.size(); ++i) {
        result.previewFillVerts.push_back(p0);
        result.previewFillVerts.push_back(PreviewVertex(builder, face[i]));
        result.previewFillVerts.push_back(PreviewVertex(builder, face[i + 1u]));
        result.previewFillPatchIds.push_back(patchId);
    }

    for (size_t i = 0; i < face.size(); ++i) {
        result.previewWireVerts.push_back(PreviewVertex(builder, face[i]));
        result.previewWireVerts.push_back(PreviewVertex(builder, face[(i + 1u) % face.size()]));
    }
}

} // namespace

double EstimateRetopoSegmentDivisions(const Segment& segment, const RetopoMeshSettings& settings) {
    return DensityDivisionTarget(segment, settings);
}

std::unordered_map<int, RetopoSegmentSamplePlan> BuildRetopoSegmentSamplePlans(MeshingGuideView          guides,
                                                                               const RetopoMeshSettings& settings) {
    std::unordered_map<int, SegmentDivisionState> divisionStates = BuildInitialDivisionStates(guides, settings);
    const std::vector<PatchRegion>                regions        = PatchRegionsFromExplicitFaces(guides);
    EqualizeQuadFlowDivisions(regions, divisionStates);
    if (!ReconcilePatchParity(regions, divisionStates))
        return {};

    std::unordered_map<int, RetopoSegmentSamplePlan> plans;
    plans.reserve(guides.segments.size());
    for (const Segment& segment : guides.segments) {
        const auto               found = divisionStates.find(segment.id);
        const std::optional<int> divisions =
            found != divisionStates.end() ? std::optional<int>(found->second.divisions) : std::nullopt;
        RetopoSegmentSamplePlan plan = BuildSegmentSamplePlan(segment, settings, divisions);
        if (plan.samples.size() >= 2u)
            plans.emplace(segment.id, std::move(plan));
    }
    return plans;
}

RetopoMeshBuildResult RetopoMesher::Build(MeshingGuideView guides, const RetopoSurfaceProjector& projector,
                                          const RetopoMeshSettings&                settings,
                                          RetopoSurfaceProjector::PatchChartBatch* charts) {

    RetopoMeshBuildResult result;
    result.statusSeverity = RetopoMeshStatusSeverity::Error;
    const auto            network = BuildRetopoBoundaryNetwork(guides);
    if (!network.error.empty()) {
        result.status = network.error;
        return result;
    }
    guides = {network.meshing.anchors, network.meshing.segments, network.meshing.faces};
    if (guides.anchors.empty() || guides.segments.empty()) {
        result.statusSeverity = RetopoMeshStatusSeverity::Info;
        result.status         = "Draw closed guide regions to preview Retopo mesh.";
        return result;
    }

    std::vector<PatchRegion> regions = PatchRegionsFromExplicitFaces(guides);
    if (regions.empty()) {
        const bool hasSuppressedFace = std::any_of(guides.faces.begin(), guides.faces.end(),
                                                   [](const PatchFace& face) { return face.suppressed; });
        if (guides.faces.empty() || hasSuppressedFace)
            result.statusSeverity = RetopoMeshStatusSeverity::Info;
        result.status = guides.faces.empty()
                            ? "No closed Retopo regions found."
                            : (hasSuppressedFace ? "All closed Retopo regions are suppressed."
                                                 : "Closed Retopo regions need valid boundary cycles to preview mesh.");
        return result;
    }

    constexpr double kPreviewVertexBudget = 250000.0;
    double           estimatedVertices    = 0.0;
    if (!std::isfinite(settings.edgeLength) || settings.edgeLength <= 0.0f) {
        result.status = "Retopo spacing must be finite and positive.";
        return result;
    }
    for (const auto& segment : guides.segments) {
        if (segment.divisions < 0 || segment.divisions > 4096 ||
            (segment.closed && segment.divisions > 0 && segment.divisions < 4)) {
            result.unsupportedRegionCount = 1;
            result.divisionsConflict      = true;
            result.status                 = "Invalid explicit guide divisions; closed guides need at least four edges.";
            return result;
        }
    }
    for (const auto& region : regions) {
        double perimeterDivisions = 0.0;
        for (int id : region.segments) {
            const auto* segment = FindSegment(guides, id);
            if (!segment)
                continue;
            const auto   fixed = FixedBoundaryDivisionCount(*segment);
            const double divisions =
                fixed ? *fixed
                : segment->divisions > 0
                    ? segment->divisions
                    : std::max(1.0, std::ceil(static_cast<double>(PolylineLength(segment->renderPoints)) /
                                              EffectiveEdgeLength(settings))) +
                          1.0;
            if (!std::isfinite(divisions) || divisions > 4096.0) {
                result.status =
                    "Retopo preview exceeds its mesh budget. Increase Spacing or split the region with guides.";
                return result;
            }
            perimeterDivisions += divisions;
        }
        const double side = perimeterDivisions * 0.5 + 1.0;
        estimatedVertices += side * side;
        if (estimatedVertices > kPreviewVertexBudget) {
            result.status = "Retopo preview exceeds its mesh budget. Increase Spacing or split the region with guides.";
            return result;
        }
    }

    auto states = BuildInitialDivisionStates(guides, settings);
    EqualizeQuadFlowDivisions(regions, states);
    std::vector<bool> regionParityOk;
    if (!ReconcilePatchParity(regions, states, &regionParityOk)) {
        result.unsupportedRegionCount = static_cast<int>(regions.size());
        result.divisionsConflict      = true;
        result.status = "Explicit guide divisions conflict: each quad patch needs an even boundary total. Adjust "
                        "another guide or reset divisions to Auto.";
        return result;
    }
    std::vector<int> component(regions.size());
    std::iota(component.begin(), component.end(), 0);
    auto root = [&](int p) {
        while (component[p] != p) {
            component[p] = component[component[p]];
            p            = component[p];
        }
        return p;
    };
    std::map<int, int> owner;
    for (size_t p = 0; p < regions.size(); ++p)
        for (int id : regions[p].segments) {
            const auto [at, inserted] = owner.emplace(id, int(p));
            if (!inserted)
                component[root(int(p))] = root(at->second);
        }
    std::map<int, std::set<int>> componentSegments;
    std::map<int, int>           patchComponent;
    for (size_t p = 0; p < regions.size(); ++p) {
        const int c                       = root(int(p));
        patchComponent[regions[p].faceId] = c;
        componentSegments[c].insert(regions[p].segments.begin(), regions[p].segments.end());
    }
    using SamplePlans = std::unordered_map<int, RetopoSegmentSamplePlan>;
    std::unique_ptr<SamplePlans>                             segmentSamples, bestSamples;
    std::unique_ptr<RetopoMeshBuilder>                       builderOwner;
    std::unique_ptr<RetopoMeshBuilder>                       bestBuilder;
    std::unique_ptr<RetopoSurfaceProjector::PatchChartBatch> ownedCharts;
    if (!charts) {
        ownedCharts = std::make_unique<RetopoSurfaceProjector::PatchChartBatch>(projector);
        charts      = ownedCharts.get();
    }
    auto&                            chartBatch = *charts;
    std::vector<RetopoFittingDomain> domains;
    std::vector<RetopoFittingDomain> bestDomains;
    RetopoMeshBuildResult            bestResult;
    std::string                      bestError;
    int                              bestRefinementPasses = 0;
    std::string                      firstError;
    int                              refinementPasses = 0;
    for (;;) {
        result = {};
        domains.clear();
        firstError.clear();
        builderOwner.reset();
        segmentSamples = std::make_unique<SamplePlans>();
        for (const auto& segment : guides.segments) {
            const auto state = states.find(segment.id);
            if (state == states.end())
                continue;
            segmentSamples->emplace(segment.id, BuildSegmentSamplePlan(segment, settings, state->second.divisions));
        }
        builderOwner          = std::make_unique<RetopoMeshBuilder>(guides, *segmentSamples);
        auto&         builder = *builderOwner;
        std::set<int> refine;
        std::set<int> failedComponents;
        std::set<int> failedBoundaries;
        for (size_t regionIndex = 0; regionIndex < regions.size(); ++regionIndex) {
            const PatchRegion& region = regions[regionIndex];
            if (regionIndex < regionParityOk.size() && !regionParityOk[regionIndex]) {
                ++result.unsupportedRegionCount;
                result.divisionsConflict = true;
                if (firstError.empty())
                    firstError = "Explicit guide divisions conflict: each quad patch needs an even boundary total. "
                                 "Adjust another guide or reset divisions to Auto.";
                continue;
            }
            std::string error;
            bool        canRefine = false, exterior = false;
            const bool  built =
                BuildPatternPatch(result, builder, chartBatch, region, settings, error, domains, canRefine, exterior);
            if (exterior)
                continue;
            if (!built && firstError.empty())
                firstError = error;
            if (!built) {
                ++result.unsupportedRegionCount;
                if (canRefine) {
                    failedComponents.insert(patchComponent.at(region.faceId));
                    failedBoundaries.insert(region.segments.begin(), region.segments.end());
                }
                continue;
            }
            result.facePatchIds.resize(result.faces.size(), region.faceId);
            ++result.patternPatchCount;
            ++result.patchCount;
        }
        for (int c : failedComponents)
            for (int id : componentSegments.at(c)) {
                const auto at = states.find(id);
                if (at != states.end() && !at->second.fixed && at->second.divisions < 4096)
                    refine.insert(id);
            }
        if (!bestBuilder || result.unsupportedRegionCount < bestResult.unsupportedRegionCount ||
            (result.unsupportedRegionCount == bestResult.unsupportedRegionCount &&
             result.faces.size() < bestResult.faces.size())) {
            bestResult           = std::move(result);
            bestDomains          = std::move(domains);
            bestError            = firstError;
            bestBuilder          = std::move(builderOwner);
            bestSamples          = std::move(segmentSamples);
            bestRefinementPasses = refinementPasses;
        }
        if (refine.empty() || refinementPasses >= 5)
            break;
        auto refined = states;
        for (int id : refine) {
            auto& state   = refined.at(id);
            state.desired = std::min(4096.0, state.desired * 2);
            if (failedBoundaries.contains(id))
                state.minimum = std::min(4096, std::max(state.minimum, state.divisions * 2));
            state.divisions = std::max(state.minimum, int(std::clamp(std::round(state.desired), 1.0, 4096.0)));
        }
        EqualizeQuadFlowDivisions(regions, refined);
        std::vector<bool> refinedParityOk;
        if (!ReconcilePatchParity(regions, refined, &refinedParityOk))
            break;
        regionParityOk = std::move(refinedParityOk);
        double estimate = 0;
        for (const auto& region : regions) {
            double perimeter = 0;
            for (int id : region.segments)
                perimeter += refined.at(id).divisions;
            estimate += (perimeter * 0.5 + 1) * (perimeter * 0.5 + 1);
        }
        if (estimate > kPreviewVertexBudget)
            break;
        states = std::move(refined);
        ++refinementPasses;
    }
    builderOwner     = std::move(bestBuilder);
    segmentSamples   = std::move(bestSamples);
    result           = std::move(bestResult);
    domains          = std::move(bestDomains);
    firstError       = std::move(bestError);
    refinementPasses = bestRefinementPasses;
    auto& builder    = *builderOwner;
    for (const auto& segment : guides.segments) {
        const auto at = segmentSamples->find(segment.id);
        if (at != segmentSamples->end())
            result.guideDivisions[segment.sourceSegmentId > 0 ? segment.sourceSegmentId : segment.id] +=
                at->second.DivisionCount();
    }

    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> edgeUses;
    std::set<std::vector<int>>                                      uniqueFaces;
    bool                                                            valid = true;
    for (const auto& face : result.faces) {
        auto key = face;
        std::sort(key.begin(), key.end());
        valid = uniqueFaces.insert(key).second && valid;
        for (size_t i = 0; i < face.size(); ++i)
            edgeUses[std::minmax(face[i], face[(i + 1u) % face.size()])].push_back(
                {face[i], face[(i + 1u) % face.size()]});
    }
    for (const auto& [edge, uses] : edgeUses)
        if (uses.size() > 2u || (uses.size() == 2u && uses[0] != std::pair{uses[1].second, uses[1].first}))
            valid = false;
    if (!valid) {
        result                = {};
        result.statusSeverity = RetopoMeshStatusSeverity::Error;
        result.status         = "Retopo generated conflicting patch boundaries; pending guides were preserved.";
        return result;
    }

    FairRetopoMeshGeometry(builder, result.faces, domains, settings.relaxIterations, settings.relaxStrength);

    result.previewFillVerts.reserve(result.faces.size() * 6u);
    result.previewFillPatchIds.reserve(result.faces.size() * 2u);
    result.previewWireVerts.reserve(result.faces.size() * 8u);
    for (size_t faceIndex = 0; faceIndex < result.faces.size(); ++faceIndex) {
        const int patchId = faceIndex < result.facePatchIds.size() ? result.facePatchIds[faceIndex] : -1;
        AppendPreviewForFace(result, builder, result.faces[faceIndex], patchId);
    }

    std::vector<int> remap(builder.VertexCount(), -1);
    for (const auto& face : result.faces)
        for (int vertex : face)
            remap[vertex] = 0;
    for (size_t i = 0; i < remap.size(); ++i)
        if (remap[i] >= 0) {
            remap[i] = static_cast<int>(result.vertices.size());
            result.vertices.push_back(builder.Vertices()[i]);
            result.vertexBindings.push_back(builder.VertexBindings()[i]);
        }
    for (auto& face : result.faces)
        for (int& vertex : face)
            vertex = remap[vertex];

    {
        std::unordered_map<int, bool> patchHasPoleTarget;
        for (const PatchRegion& region : regions)
            if (region.hasPoleTarget)
                patchHasPoleTarget[region.faceId] = true;

        const size_t                       nv = result.vertices.size();
        std::vector<std::set<int>>         vertNeighbors(nv);
        std::vector<bool>                  onOpenBorder(nv, false);
        std::vector<int>                   vertPatchOwner(nv, -2);
        std::map<std::pair<int, int>, int> remappedEdgeCount;
        for (size_t f = 0; f < result.faces.size(); ++f) {
            const auto& face    = result.faces[f];
            const int   patchId = f < result.facePatchIds.size() ? result.facePatchIds[f] : -1;
            for (size_t i = 0; i < face.size(); ++i) {
                const int a = face[i];
                const int b = face[(i + 1u) % face.size()];
                vertNeighbors[a].insert(b);
                vertNeighbors[b].insert(a);
                ++remappedEdgeCount[std::minmax(a, b)];
                if (vertPatchOwner[a] == -2)
                    vertPatchOwner[a] = patchId;
                else if (vertPatchOwner[a] != patchId)
                    vertPatchOwner[a] = -1;
            }
        }
        for (const auto& [edge, count] : remappedEdgeCount) {
            if (count < 2) {
                onOpenBorder[edge.first]  = true;
                onOpenBorder[edge.second] = true;
            }
        }
        std::vector<Vec3> remappedNormals(nv, Vec3{0.0f, 1.0f, 0.0f});
        for (size_t oldIdx = 0; oldIdx < remap.size(); ++oldIdx) {
            if (remap[oldIdx] >= 0) {
                const auto& sp = builder.SurfacePointAt(int(oldIdx));
                if (sp.hasNormal && sp.normal.LengthSq() > 1e-12f)
                    remappedNormals[static_cast<size_t>(remap[oldIdx])] = sp.normal.Normalized();
            }
        }
        for (size_t v = 0; v < nv; ++v) {
            if (onOpenBorder[v])
                continue;
            const int valence = static_cast<int>(vertNeighbors[v].size());
            if (valence == 4 || valence < 3)
                continue;
            RetopoMeshPole pole;
            pole.vertexIndex    = static_cast<int>(v);
            pole.valence        = valence;
            pole.patchId        = vertPatchOwner[v] >= 0 ? vertPatchOwner[v] : -1;
            pole.world          = result.vertices[v];
            pole.normal         = remappedNormals[v];
            pole.draggable      = pole.patchId >= 0;
            pole.isPinnedTarget = pole.patchId >= 0 && patchHasPoleTarget.contains(pole.patchId);
            result.poles.push_back(pole);
        }
    }

    if (!result.HasMesh()) {
        result.statusSeverity = RetopoMeshStatusSeverity::Error;
        result.status =
            firstError.empty() ? "Retopo regions were found, but no valid mesh faces were generated." : firstError;
        return result;
    }

    std::ostringstream stream;
    stream << "Retopo preview: " << result.patchCount << " patch";
    if (result.patchCount != 1)
        stream << "es";
    stream << ", " << result.faces.size() << " quads";
    stream << ".";
    if (result.unsupportedRegionCount > 0)
        stream << " Skipped " << result.unsupportedRegionCount << " region(s).";
    if (!firstError.empty())
        stream << " " << firstError;
    if (refinementPasses > 0)
        stream << " Refined curved regions for valid surface cells.";
    result.status         = stream.str();
    result.statusSeverity = result.unsupportedRegionCount > 0
                                ? RetopoMeshStatusSeverity::Warning
                                : RetopoMeshStatusSeverity::Info;
    return result;
}

} // namespace clay::retopo
